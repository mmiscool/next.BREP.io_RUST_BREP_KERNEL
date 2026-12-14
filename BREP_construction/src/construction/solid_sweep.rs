//! The sweep of a SOLID: everything a tool passes through as it moves, inside a
//! region the caller names (the workpiece it is cut from).
//!
//! ## What is built, and why it reduces to a plane
//!
//! The boundary of a swept solid is an envelope: at each instant the tool's
//! surface touches the sweep along its characteristic curve (where the motion's
//! velocity is tangent to the surface), and the sweep's wall is the union of
//! those curves. In general that wall has no simpler description. In the three
//! classes built here it is invariant under a motion, so the region is a planar
//! region carried by that motion:
//!
//! | class | tool | invariance | planar region | solid |
//! |---|---|---|---|---|
//! | SCREW | a solid of revolution | the screw | the section square to the screw axis | a loft through screwed copies |
//! | TURN | a solid of revolution | the turn | the meridian section | a revolve |
//! | PLANAR | a prism | the prism's direction | the union of the moving outline | an extrude |
//!
//! For a SCREW (axial advance `c` per radian) the reduced coordinates of a point
//! are `(ℓ, o) = (ρ, α − z/c)`, both unchanged by the screw; for a TURN they are
//! `(ρ, z)`; for a PLANAR motion `(ρ, α)` in the workpiece's frame. In each the
//! region is described per LEVEL `ℓ` as a set of intervals of `o`.
//!
//! ## The region engine
//!
//! At a level the interval ends are local extrema of `o` over the images of the
//! tool's boundary: on a face patch `S(u, v)` (a meridian piece revolved; an
//! outline piece carried through time) Newton solves `ℓ(S) = ℓ₀`,
//! `det(∇o, ∇ℓ) = 0` from seeds on a grid; on a sharp edge (a meridian corner
//! revolved; an outline vertex carried through time; the outline at either end of
//! the motion) the ends are the roots of `ℓ = ℓ₀`. These are CANDIDATES; a
//! membership oracle (does the point's preimage under the motion meet the tool,
//! for some time in the range, by the tool's signed distance) classifies the
//! gaps between them, so the intervals are exact at every level. This is what
//! survives where the characteristic degenerates: a grinding wheel set along its
//! helix has a whole circle of characteristic points, which tracing the
//! characteristic by parameter cannot follow, but the level extremes can.
//!
//! The levels are scanned for EVENTS — an interval born at a tip, two lobes
//! merging, an interval end changing the boundary piece it lies on — solved by
//! bisection. Between events each interval end is a smooth function of the
//! level, sampled at levels clustered at both ends (`ℓ − ℓa ∝ σ²`, so a square
//! root tip is smooth in `σ`) and interpolated as its own cubic edge. Along
//! each event level the boundary runs along the level itself (an arc, or a
//! straight line for the turn) where the intervals above and below differ.
//!
//! ## The contract
//!
//! Each returned body equals the sweep inside the clip region: levels in
//! `clip.radius`, axial positions in `clip.axial`, angles in `clip.angle`. The
//! caller cuts a workpiece that lies inside that region. A screw or turn whose
//! first or last position reaches the clip region is refused, because there the
//! sweep is not invariant; a planar sweep includes its end positions exactly.
//!
//! FOLDS. Two lobes of a space can merge where one face's envelope turns back
//! (the plus-cut wheel's arm tip, ρ = 20). Where the face's fold Newton reaches
//! the point it is a critical point like a tip; where it cannot (that envelope's
//! level varies by 1e-4 along it, too flat for nested differences), the merge is
//! located from the gap's own √ law: gap² fitted as a quadratic in the level at
//! three levels just below, its root the merge level (4e-11 from ρ = 20).
//!
//! ## Not built yet (refused, never approximated)
//!
//! - A source whose level is constant along it (a vertex turning about the
//!   clip's own axis) reads as roots everywhere; keep the clip's axis off such
//!   a turn's axis.
//! - Motions outside the three classes (two turns about skew axes: the
//!   tumbling torus).
use crate::{
    extrude_profile_brep, interpolate_curve, loft_profile_brep, make_arc, make_line,
    revolve_profile_brep_seamed, BrepSolid, KernelRefusal, KernelStage, NurbsCurve, OrRefuse, Vec3,
};
use std::f64::consts::{PI, TAU};

/// One piece of a planar outline, in the outline's own 2D coordinates.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum OutlinePiece {
    /// The segment from `from` to `to`.
    Line { from: [f64; 2], to: [f64; 2] },
    /// The arc about `centre` of `radius`, from angle `start` to angle `end`
    /// (radians; `end < start` runs clockwise). A full circle is `0 → 2π`.
    Arc { centre: [f64; 2], radius: f64, start: f64, end: f64 },
    /// The elliptic arc about `centre` with semi-axis `semi[0]` along the
    /// direction at angle `rotation` (radians from the first coordinate) and
    /// `semi[1]` square to it, from eccentric angle `start` to `end` (radians;
    /// `end < start` runs clockwise): the points `centre + R(rotation)·(semi[0]
    /// cos θ, semi[1] sin θ)`. A whole ellipse is `0 → 2π`. Taken by the region
    /// engine of [`sweep_solid_within`] (a solid of revolution's meridian, a
    /// prism's outline); refused by the whole sweep.
    Ellipse { centre: [f64; 2], semi: [f64; 2], rotation: f64, start: f64, end: f64 },
}

impl OutlinePiece {
    fn point(&self, s: f64) -> [f64; 2] {
        match *self {
            OutlinePiece::Line { from, to } => {
                [from[0] + (to[0] - from[0]) * s, from[1] + (to[1] - from[1]) * s]
            }
            OutlinePiece::Arc { centre, radius, start, end } => {
                let angle = start + (end - start) * s;
                [centre[0] + radius * angle.cos(), centre[1] + radius * angle.sin()]
            }
            OutlinePiece::Ellipse { centre, semi, rotation, start, end } => {
                ellipse_point(centre, semi, rotation, start + (end - start) * s)
            }
        }
    }

    /// The derivative of [`Self::point`] with respect to `s`.
    fn tangent(&self, s: f64) -> [f64; 2] {
        match *self {
            OutlinePiece::Line { from, to } => [to[0] - from[0], to[1] - from[1]],
            OutlinePiece::Arc { radius, start, end, .. } => {
                let angle = start + (end - start) * s;
                let k = radius * (end - start);
                [-k * angle.sin(), k * angle.cos()]
            }
            OutlinePiece::Ellipse { semi, rotation, start, end, .. } => {
                let theta = start + (end - start) * s;
                let (x, y) = (-semi[0] * theta.sin() * (end - start), semi[1] * theta.cos() * (end - start));
                let (c, s) = (rotation.cos(), rotation.sin());
                [c * x - s * y, s * x + c * y]
            }
        }
    }

    fn is_full_circle(&self) -> bool {
        matches!(*self, OutlinePiece::Arc { start, end, .. } | OutlinePiece::Ellipse { start, end, .. } if ((end - start).abs() - TAU).abs() < 1e-12)
    }

    /// Unsigned distance from `p` to the piece.
    fn distance(&self, p: [f64; 2]) -> f64 {
        match *self {
            OutlinePiece::Line { from, to } => {
                let d = [to[0] - from[0], to[1] - from[1]];
                let length2 = d[0] * d[0] + d[1] * d[1];
                let t = if length2 > 0.0 {
                    (((p[0] - from[0]) * d[0] + (p[1] - from[1]) * d[1]) / length2).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                let q = [from[0] + d[0] * t - p[0], from[1] + d[1] * t - p[1]];
                q[0].hypot(q[1])
            }
            OutlinePiece::Arc { centre, radius, start, end } => {
                let v = [p[0] - centre[0], p[1] - centre[1]];
                let angle = v[1].atan2(v[0]);
                if self.is_full_circle() || angle_within(angle, start, end) {
                    (v[0].hypot(v[1]) - radius).abs()
                } else {
                    let a = self.point(0.0);
                    let b = self.point(1.0);
                    (a[0] - p[0]).hypot(a[1] - p[1]).min((b[0] - p[0]).hypot(b[1] - p[1]))
                }
            }
            OutlinePiece::Ellipse { centre, semi, rotation, start, end } => {
                // Every point of the ellipse where the distance is critical,
                // kept where it lies on the arc, and the arc's ends.
                let (c, s) = (rotation.cos(), rotation.sin());
                let local = [c * (p[0] - centre[0]) + s * (p[1] - centre[1]), -s * (p[0] - centre[0]) + c * (p[1] - centre[1])];
                let mut best = [self.point(0.0), self.point(1.0)]
                    .iter()
                    .map(|q| (q[0] - p[0]).hypot(q[1] - p[1]))
                    .fold(f64::INFINITY, f64::min);
                for theta in ellipse_critical_angles(semi, local) {
                    if self.is_full_circle() || angle_within(theta, start, end) {
                        let q = ellipse_point(centre, semi, rotation, theta);
                        best = best.min((q[0] - p[0]).hypot(q[1] - p[1]));
                    }
                }
                best
            }
        }
    }

    /// Crossings of the ray from `p` towards +x with the piece (for the parity
    /// inside test). Half-open in y so a vertex is counted once.
    fn ray_crossings(&self, p: [f64; 2]) -> usize {
        match *self {
            OutlinePiece::Line { from, to } => {
                let (a, b) = (from, to);
                if (a[1] > p[1]) != (b[1] > p[1]) {
                    let x = a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
                    usize::from(x > p[0])
                } else {
                    0
                }
            }
            OutlinePiece::Arc { centre, radius, start, end } => {
                let dy = p[1] - centre[1];
                if dy.abs() >= radius {
                    return 0;
                }
                let dx = (radius * radius - dy * dy).sqrt();
                let mut count = 0;
                for x in [centre[0] - dx, centre[0] + dx] {
                    if x <= p[0] {
                        continue;
                    }
                    let angle = dy.atan2(x - centre[0]);
                    if self.is_full_circle() || angle_within(angle, start, end) {
                        // Half-open at the arc's own ends, like the segment rule:
                        // count an end only where the arc leaves upwards.
                        count += 1;
                    }
                }
                count
            }
            OutlinePiece::Ellipse { centre, semi, rotation, start, end } => {
                // The segments' rule, half-open in y: count each change of
                // "above p" (y > p.y) along the arc, where it happens, if
                // that place lies to the right of p. y(θ) = cy + A cos θ +
                // B sin θ with A = a sin φ, B = b cos φ; it meets p.y at the
                // roots θ = atan2(B, A) ± acos((p.y − cy)/r).
                let (a, b) = (semi[0] * rotation.sin(), semi[1] * rotation.cos());
                let r = a.hypot(b);
                let target = p[1] - centre[1];
                let span = end - start;
                let at = |fraction: f64| ellipse_point(centre, semi, rotation, start + span * fraction);
                let above = |q: [f64; 2]| q[1] > p[1];
                // An end within rounding of p's height is on it, as the
                // segment beside it reads its exact vertex (not above).
                let snap = 1e-12 * (1.0 + semi[0].max(semi[1]) + centre[0].abs().max(centre[1].abs()));
                let above_end = |q: [f64; 2]| q[1] > p[1] + snap;
                // Roots as fractions of the arc, in order.
                let mut cuts: Vec<f64> = Vec::new();
                if target.abs() < r {
                    let base = b.atan2(a);
                    let spread = (target / r).acos();
                    for theta in [base + spread, base - spread] {
                        let fraction = ((theta - start) * span.signum()).rem_euclid(TAU) / span.abs();
                        // a root at an end is that end's
                        let full = self.is_full_circle();
                        if (full && fraction < 1.0) || (fraction > 1e-12 && fraction < 1.0 - 1e-12) {
                            cuts.push(fraction);
                        }
                    }
                }
                cuts.sort_by(|x, y| x.total_cmp(y));
                let full = self.is_full_circle();
                // Breakpoints: the arc's ends (not for a whole ellipse) and its roots.
                let mut marks: Vec<f64> = Vec::with_capacity(cuts.len() + 2);
                if !full {
                    marks.push(0.0);
                }
                marks.extend(&cuts);
                if !full {
                    marks.push(1.0);
                }
                if marks.is_empty() {
                    return 0;
                }
                let state_at = |k: usize| -> bool {
                    // the state just after mark k (between it and the next)
                    let next = if k + 1 < marks.len() { marks[k + 1] } else if full { marks[0] + 1.0 } else { 1.0 };
                    above(at(0.5 * (marks[k] + next)))
                };
                let mut count = 0;
                for k in 0..marks.len() {
                    let before = if k > 0 {
                        state_at(k - 1)
                    } else if full {
                        state_at(marks.len() - 1)
                    } else {
                        above_end(at(0.0))
                    };
                    let after = if !full && k + 1 == marks.len() { above_end(at(1.0)) } else { state_at(k) };
                    if before != after && at(marks[k])[0] > p[0] {
                        count += 1;
                    }
                }
                count
            }
        }
    }
}

/// The eccentric angles of every point of the ellipse of semi-axes `semi`
/// (centred, unrotated) where the distance to `q` is critical. The foot of the
/// normal through `q` is `(a²x/(a²+t), b²y/(b²+t))` at each root of
/// `F(t) = (a x/(a²+t))² + (b y/(b²+t))² = 1`: one past the nearer pole (the
/// nearest point), none or two between the poles, one before the farther
/// pole (the farthest). A coordinate of `q` on an axis loses its term: the
/// vertices and the feet at that pole are added as candidates always.
fn ellipse_critical_angles(semi: [f64; 2], q: [f64; 2]) -> Vec<f64> {
    let [a, b] = semi;
    let (x, y) = (q[0], q[1]);
    let big = |t: f64| (a * x / (a * a + t)).powi(2) + (b * y / (b * b + t)).powi(2) - 1.0;
    let angle = |t: f64| {
        let (u, v) = (a * x / (a * a + t), b * y / (b * b + t));
        v.atan2(u)
    };
    let mut out = vec![0.0, std::f64::consts::FRAC_PI_2, PI, -std::f64::consts::FRAC_PI_2];
    // At a pole whose term vanishes (q on that axis) the feet are the limits
    // there: x/(a² − b²)·a = cos θ at t = −b², y/(b² − a²)·b = sin θ at t = −a².
    // Every candidate is a point of the ellipse, so an extra one never reads
    // a distance short.
    if (a - b).abs() > 0.0 {
        let cos = a * x / (a * a - b * b);
        if cos.abs() <= 1.0 {
            out.push(cos.acos());
            out.push(-cos.acos());
        }
        let sin = b * y / (b * b - a * a);
        if sin.abs() <= 1.0 {
            out.push(sin.asin());
            out.push(PI - sin.asin());
        }
    }
    let bisect = |mut lo: f64, mut hi: f64| -> f64 {
        // `big` changes sign between lo and hi
        let up = big(lo) < 0.0;
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if mid <= lo || mid >= hi {
                break;
            }
            if (big(mid) < 0.0) == up {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    };
    let (p_far, p_near) = { let (s, t) = (-(a * a), -(b * b)); if s < t { (s, t) } else { (t, s) } };
    let scale = a.max(b) * (a.max(b) + x.hypot(y));
    // Past the nearer pole F falls from +∞ (or its finite value) to −1.
    {
        let mut hi = p_near + scale.max(1.0);
        while big(hi) > 0.0 {
            hi = p_near + 2.0 * (hi - p_near);
        }
        let lo = p_near + 1e-300f64.max(1e-15 * scale);
        if big(lo) > 0.0 {
            out.push(angle(bisect(lo, hi)));
        }
    }
    // Between the poles F is convex: at its least, two roots where it dips below 1.
    if p_near - p_far > 0.0 {
        let (mut lo, mut hi) = (p_far, p_near);
        for _ in 0..200 {
            let m1 = lo + (hi - lo) / 3.0;
            let m2 = hi - (hi - lo) / 3.0;
            if big(m1) < big(m2) { hi = m2 } else { lo = m1 }
        }
        let least = 0.5 * (lo + hi);
        if big(least) < 0.0 {
            let pad = 1e-15 * scale.max(1.0);
            out.push(angle(bisect(least, p_near - pad)));
            out.push(angle(bisect(p_far + pad, least)));
        }
    }
    out
}

/// The point of an ellipse at eccentric angle `theta` (see [`OutlinePiece::Ellipse`]).
pub(crate) fn ellipse_point(centre: [f64; 2], semi: [f64; 2], rotation: f64, theta: f64) -> [f64; 2] {
    let (x, y) = (semi[0] * theta.cos(), semi[1] * theta.sin());
    let (c, s) = (rotation.cos(), rotation.sin());
    [centre[0] + c * x - s * y, centre[1] + s * x + c * y]
}

/// Is `angle` on the arc that runs from `start` to `end` (either sense)?
fn angle_within(angle: f64, start: f64, end: f64) -> bool {
    let (low, high) = if end >= start { (start, end) } else { (end, start) };
    let shifted = low + (angle - low).rem_euclid(TAU);
    shifted <= high
}

fn scale_of(outline: &[OutlinePiece]) -> f64 {
    outline
        .iter()
        .flat_map(|piece| [piece.point(0.0), piece.point(1.0)])
        .map(|p| p[0].abs().max(p[1].abs()))
        .fold(1.0f64, f64::max)
}

/// Signed distance to a closed outline (negative inside).
pub fn outline_signed_distance(outline: &[OutlinePiece], p: [f64; 2]) -> f64 {
    let distance = outline
        .iter()
        .map(|piece| piece.distance(p))
        .fold(f64::INFINITY, f64::min);
    let crossings: usize = outline.iter().map(|piece| piece.ray_crossings(p)).sum();
    if crossings % 2 == 1 {
        -distance
    } else {
        distance
    }
}

fn validate_outline(outline: &[OutlinePiece], what: &str) -> Result<(), KernelRefusal> {
    if outline.is_empty() {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "outline_empty",
            format!("sweepSolidWithin: the {what} outline is empty"),
        ));
    }
    let scale = outline
        .iter()
        .flat_map(|piece| [piece.point(0.0), piece.point(1.0)])
        .map(|p| p[0].abs().max(p[1].abs()))
        .fold(1.0f64, f64::max);
    for piece in outline {
        if let OutlinePiece::Ellipse { semi, rotation, start, end, centre } = *piece {
            let finite = semi.iter().chain(&centre).chain([&rotation, &start, &end]).all(|x| x.is_finite());
            if !(finite && semi[0] > 0.0 && semi[1] > 0.0 && start != end) {
                return Err(KernelRefusal::input(
                    KernelStage::Collect,
                    "outline_ellipse",
                    format!("sweepSolidWithin: an ellipse of the {what} outline needs positive semi-axes and a span"),
                ));
            }
        }
    }
    for (index, piece) in outline.iter().enumerate() {
        let next = &outline[(index + 1) % outline.len()];
        let a = piece.point(1.0);
        let b = next.point(0.0);
        if (a[0] - b[0]).hypot(a[1] - b[1]) > 1e-9 * scale {
            return Err(KernelRefusal::input(
                KernelStage::Collect,
                "outline_open",
                format!("sweepSolidWithin: the {what} outline is not closed after piece {index}"),
            ));
        }
    }
    Ok(())
}

/// The moving tool.
#[derive(Clone, Debug)]
pub enum SweptTool {
    /// A solid of revolution: the region `meridian` bounds in the half-plane
    /// spanned by `radial` (first coordinate, the distance from the axis, ≥ 0)
    /// and `axis_direction` (second coordinate), turned about the axis through
    /// `axis_origin`.
    Revolved {
        axis_origin: Vec3,
        axis_direction: Vec3,
        radial: Vec3,
        meridian: Vec<OutlinePiece>,
    },
    /// A prism: the region `outline` bounds in the plane through `origin`
    /// spanned by `x_axis` and `normal × x_axis`, extended along `normal` from
    /// `from` to `to`.
    Prism {
        origin: Vec3,
        normal: Vec3,
        x_axis: Vec3,
        outline: Vec<OutlinePiece>,
        from: f64,
        to: f64,
    },
    /// A bar: the region `section` bounds (curves end to end round a closed
    /// loop, lying in the plane through `origin` square to `normal`), extended
    /// along `normal` from height `from` to `to`. Its sides lean inward by
    /// `draft` radians: at height `h` the section is the given one moved
    /// inward by `h·tan(draft)` (outward where that is negative). Swept by a
    /// screw about the clip's axis, whichever way the bar points.
    Bar {
        origin: Vec3,
        normal: Vec3,
        section: Vec<NurbsCurve>,
        from: f64,
        to: f64,
        draft: f64,
    },
}

/// One elementary motion, linear in the motion parameter `t`: a turn of
/// `turn·t` radians, right-handed about the axis through `axis_origin` along
/// `axis_direction`, together with an advance of `advance·t` along it. A turn
/// alone is `advance = 0`, a slide alone is `turn = 0`.
#[derive(Clone, Copy, Debug)]
pub struct ScrewStep {
    pub axis_origin: Vec3,
    pub axis_direction: Vec3,
    pub turn: f64,
    pub advance: f64,
}

/// A rigid motion: the steps applied in order (the first to the tool first),
/// for `t` from `from` to `to`.
#[derive(Clone, Debug)]
pub struct SolidMotion {
    pub steps: Vec<ScrewStep>,
    pub from: f64,
    pub to: f64,
}

/// The region the result must agree with the sweep in, about an axis: levels
/// (distance from the axis) in `radius`, axial positions in `axial` (measured
/// from `axis_origin`), and polar angles in `angle` (from `reference`,
/// right-handed about the axis), when given.
#[derive(Clone, Copy, Debug)]
pub struct SweepClip {
    pub axis_origin: Vec3,
    pub axis_direction: Vec3,
    pub reference: Vec3,
    pub radius: [f64; 2],
    pub axial: [f64; 2],
    pub angle: Option<[f64; 2]>,
}

/// The prefix of every refusal of this operation.
pub const SOLID_SWEEP_REFUSAL: &str = "sweepSolidWithin";

/// Words of the refusal for a level the sweep covers at every angle.
const WHOLE_LEVEL: &str = "the sweep covers every angle at level";

/// Turns of a thread each row of faces carries (measured: shorter rows cost more
/// meshing, longer ones more edge reading).
const TURNS_PER_ROW: f64 = 2.0;

/// `BREP_SWEEP_THREAD_ROWS` (default on; `=0` one body-long face per wall and the
/// boolean for the clip): a thread is built a few turns at a time, since readings
/// over a face cost the square of its length.
/// Faster level reading (default on; `BREP_SWEEP_FAST_LEVELS=0` restores the plain reading): an edge source's samples are reduced
/// once, not at every level (their levels do not depend on the level read),
/// and a face's extremum Newton stops once its residual is settled far inside
/// the acceptance (the differenced Jacobian is noise past that).
fn fast_levels_on() -> bool {
    crate::switch!("BREP_SWEEP_FAST_LEVELS", true)
}

/// `BREP_SWEEP_EXTREMUM_JET` (default on; `=0` differences it): a face's extremum Newton
/// reads the residual's gradients of the reduced coordinates exactly (from the
/// source's own derivatives) instead of by central differences. The differenced
/// residual costs five points and carries noise at its own stopping bar, so the
/// Newton ran on into failed line searches; the exact one settles.
pub(crate) fn extremum_jet_on() -> bool {
    crate::switch!("BREP_SWEEP_EXTREMUM_JET", true)
}

/// `BREP_SWEEP_EXTREMUM_JET_CHECK` (default off): every level read both
/// ways and compared, the differenced reading kept; the tally is this
/// thread's [`extremum_jet_check_take`].
fn extremum_jet_check_on() -> bool {
    crate::switch!("BREP_SWEEP_EXTREMUM_JET_CHECK", false)
}

/// `BREP_SWEEP_CRITICAL_EVENTS` (on by default; `=0` restores the plain
/// bisection): a scan interval whose two ends
/// differ, with one source's critical level inside it, first reads just
/// below and just above that level (`CRITICAL_EVENT_STEP` of the scale). If
/// the structure changes across the pair, the event is the critical level
/// itself (only where the count of intervals changes across it, a birth or
/// death): the break the bisection's event is snapped to anyway (within
/// `1e-5` of the scale, no other critical nearer). The two outer parts are
/// searched as before. A tip's event no longer bisects to `1e-13` of the
/// scale through some forty cold reads (the 0.27.0 torus-screwed row: about
/// 40% of its build).
pub(crate) fn critical_events_on() -> bool {
    crate::switch!("BREP_SWEEP_CRITICAL_EVENTS", true)
}

/// `BREP_SWEEP_CRITICAL_EVENTS_CHECK` (default off): the scan's events found
/// both ways, the snapped breaks compared, the bisection's kept; the tally
/// is this thread's [`critical_events_check_take`].
fn critical_events_check_on() -> bool {
    crate::switch!("BREP_SWEEP_CRITICAL_EVENTS_CHECK", false)
}

/// How far either side of a critical level the shortcut reads, to the scale:
/// a tenth of the snap's reach, so the event it names is the one the snap
/// would give.
const CRITICAL_EVENT_STEP: f64 = 1e-6;

thread_local! {
    static CRITICAL_EVENTS_CHECK: std::cell::Cell<(u64, u64, u64)> = const { std::cell::Cell::new((0, 0, 0)) };
}

/// (scans compared, scans whose snapped breaks differed or whose shortcut
/// refused, events the shortcut named) on this thread since the last call.
pub fn critical_events_check_take() -> (u64, u64, u64) {
    CRITICAL_EVENTS_CHECK.with(|cell| cell.replace((0, 0, 0)))
}

fn critical_events_record(compared: u64, differed: u64, named: u64) {
    CRITICAL_EVENTS_CHECK.with(|cell| {
        let (a, b, c) = cell.get();
        cell.set((a + compared, b + differed, c + named));
    });
}

/// How far (to the scale) the two readings of a level's ends may part: the
/// differenced reading's own error where a contour grazes (a disc carried by
/// two turns, near its start pose's farthest reach, read its ends 1.7e-9 and
/// 2.1e-9 rad off an independent 40-digit solve of the extremum, the exact
/// reading 1e-12 and 1e-15).
const JET_CHECK_BAR: f64 = 2e-8;

/// The level's gradient (to the scale, per unit of a source's parameter)
/// below which the extremum Newton keeps the differenced residual: about a
/// tip, where the contour closes on a point, its ends move as the root of the
/// level's distance from the tip's, and the two readings of the condition part
/// by more than either's error away from it (a ball turned about an axis read
/// its Pappus volume 7x closer differenced).
const JET_GRADIENT_FLOOR: f64 = 1e-3;

/// How near (to the scale) a critical level a reading counts as at a tip.
/// There the differenced reading is the one that strays: the rod less a
/// screwed torus, 1e-5 and 6e-5 above its tip level, read its ends 2.7e-8 and
/// 1.6e-9 off an independent extremum of the contour (40 digits), the exact
/// reading 5e-14 and 7e-13.
const JET_CHECK_TIP: f64 = 1e-4;

/// The check mode's tally on one thread.
#[derive(Clone, Copy, Debug, Default)]
pub(crate) struct JetCheck {
    /// Levels read both ways.
    pub levels: usize,
    /// Levels whose readings differ (another count of intervals, an end past
    /// the bar, or one refusing), away from every tip.
    pub mismatches: usize,
    /// Those within `JET_CHECK_TIP` of a critical level.
    pub near_tip: usize,
    /// The largest end difference there, to the scale, where both read as
    /// many intervals.
    pub worst_tip: f64,
    /// Levels there read with another count of intervals. A ball turned about
    /// an axis through its centre's circle: the plain reading holds nothing at
    /// levels 1e-6 about its centre's, where its poles sit and its whole
    /// diameter lies; the exact one holds the diameter.
    pub tip_counts: usize,
    /// Levels read alike but whose ends two sources name differently (a tie).
    pub relabelled: usize,
    /// The largest end difference away from the tips, to the scale.
    pub worst_end: f64,
    /// Residuals compared at a Newton's seed, and the largest difference of
    /// the extremum condition between the two (the differenced one's own error
    /// included).
    pub residuals: usize,
    pub worst_residual: f64,
}

thread_local! {
    static JET_CHECK: std::cell::Cell<JetCheck> = std::cell::Cell::new(JetCheck::default());
}

fn jet_check_record(update: impl FnOnce(&mut JetCheck)) {
    JET_CHECK.with(|cell| {
        let mut stats = cell.get();
        update(&mut stats);
        cell.set(stats);
    });
}

/// This thread's check tally, reset.
#[allow(dead_code)]
pub(crate) fn extremum_jet_check_take() -> JetCheck {
    JET_CHECK.with(|cell| cell.replace(JetCheck::default()))
}

/// The check mode at a Newton's seed: the exact residual's extremum
/// condition against the differenced one's.
fn jet_check_residual(engine: &Engine, source: Source, level: f64, u: f64, v: f64, hu: f64, hv: f64) {
    let Some((_, (lu, ou), (lv, ov))) = engine.source_reduced_jet(source, u, v) else { return };
    // About a tip the exact residual is not read (below).
    if lu.hypot(lv) < JET_GRADIENT_FLOOR * engine.scale {
        return;
    }
    // Where the differences would read past a domain's end (a bar's side clamps there, a closed
    // section's seam included, so they read half the slope) there is no fair reading to compare with.
    let (ur, vr, v_periodic) = engine.domain(source);
    let u_periodic = engine.u_periodic(source) && !matches!(source, Source::BarSide { .. });
    if (!u_periodic && (u - hu < ur[0] || u + hu > ur[1])) || (!v_periodic && (v - hv < vr[0] || v + hv > vr[1])) {
        return;
    }
    let _ = level;
    let (lu1, ou1) = engine.source_reduced(source, u + hu, v);
    let (lu0, ou0) = engine.source_reduced(source, u - hu, v);
    let (lv1, ov1) = engine.source_reduced(source, u, v + hv);
    let (lv0, ov0) = engine.source_reduced(source, u, v - hv);
    let (dlu, dlv) = ((lu1 - lu0) / (2.0 * hu), (lv1 - lv0) / (2.0 * hv));
    let dou = engine.o_difference(ou1, ou0) / (2.0 * hu);
    let dov = engine.o_difference(ov1, ov0) / (2.0 * hv);
    let exact = (ou * lv - ov * lu) / lu.hypot(lv).max(1e-300);
    let plain = (dou * dlv - dov * dlu) / dlu.hypot(dlv).max(1e-300);
    // Relative to the condition's own size (that of ∇o).
    let size = ou.hypot(ov).max(1e-12);
    jet_check_record(|stats| {
        stats.residuals += 1;
        stats.worst_residual = stats.worst_residual.max((exact - plain).abs() / size);
    });
}

/// `BREP_SWEEP_LEVEL_EDGES` (default on; `=0` scans the whole grid): a face's crossings of a
/// level are read from the grid edges whose levels span it, binned once,
/// instead of every edge of the grid at every level. The same crossings in
/// the same order: the reading is unchanged to the bit.
fn level_edges_on() -> bool {
    crate::switch!("BREP_SWEEP_LEVEL_EDGES", true)
}

/// `BREP_SWEEP_EDGE_TIPS` (default on; `=0` skips them): a closed edge's
/// extremum of the level at its parameter's seam is one of its critical
/// levels too (the scan read interior samples only, so a circle whose seam
/// sits at its farthest or nearest point lost that tip).
/// `BREP_SWEEP_APEX_BREAKS` (default on; `=0` reads them as events only): a
/// solid of revolution's point on its own axis breaks the bands at its level.
fn apex_breaks_on() -> bool {
    crate::switch!("BREP_SWEEP_APEX_BREAKS", true)
}

/// `BREP_SWEEP_BAR_JET` (default on; `=0` differences it): the extremum
/// Newton's exact residual on a bar's sides too.
fn bar_jet_on() -> bool {
    crate::switch!("BREP_SWEEP_BAR_JET", true)
}

fn edge_tips_on() -> bool {
    crate::switch!("BREP_SWEEP_EDGE_TIPS", true)
}


fn thread_rows_on() -> bool {
    crate::switch!("BREP_SWEEP_THREAD_ROWS", true)
}

/// `BREP_SWEEP_WHOLE_TURN` (default on; `=0` restores the refusal): a turn
/// through a whole revolution or more about the clip's axis is built even where
/// its ends lie in the clip; its sweep is the tool's (ρ, z) shadow turned round.
fn whole_turn_on() -> bool {
    crate::switch!("BREP_SWEEP_WHOLE_TURN", true)
}

/// `BREP_SWEEP_WHOLE_LEVEL` (default on; `=0` restores the refusal): a screw's
/// sweep whose turns meet at a crest, built as the clip less what stays.
fn whole_level_on() -> bool {
    crate::switch!("BREP_SWEEP_WHOLE_LEVEL", true)
}

/// `BREP_SWEEP_SCREW_CARRY` (default on; `=0` restores the cubic loft): every
/// screw sweep's walls are carried along the screw to high order, as a bar's
/// and a crest's always are, instead of lofted as a cubic through 64 sections a
/// turn (which stands r·h⁴/384 off the screw: 1e-6 at a groove's floor).
fn screw_carry_on() -> bool {
    crate::switch!("BREP_SWEEP_SCREW_CARRY", true)
}

/// `BREP_SWEEP_APEX_TIP` (default on; `=0` off): a point of a solid of
/// revolution on its own axis (a cone's apex) is a critical point of the faces
/// that meet there. It revolves into nothing, so no edge carries it, and a
/// groove whose tip it cuts would end where bisection first sees the level's
/// contour (3.5e-7 short of a cone point's tip) instead of at the point itself.
fn apex_tip_on() -> bool {
    crate::switch!("BREP_SWEEP_APEX_TIP", true)
}

/// `BREP_SWEEP_SEED_BANDS` (default on; `=0` seeds from every tip at every
/// level): a face's tip seeds the extremum Newton only at levels whose contour
/// about it could miss every grid node, those within the grid's levels about
/// it. Beyond them the contour reaches a node and the grid's own crossings
/// seed it. A face whose level does not change along the motion (a prism's
/// side turned about its own axis) has a ridge of near-ties that reads as
/// hundreds of tips, and seeding each at every level was nearly all of a
/// clipped sweep's time.
fn seed_bands_on() -> bool {
    crate::switch!("BREP_SWEEP_SEED_BANDS", true)
}

/// `BREP_SWEEP_LEAN_WALLS` (default on; `=0` restores the quintic through 48
/// sections a turn and the cubic through every sample): a carried screw
/// sweep's walls in few spans. Along the screw, the carry is of degree 2·`LEAN_CARRY_ORDER` + 1
/// through that many derivatives, `LEAN_CARRY_PER_TURN` spans a turn, instead
/// of the quintic through 48 (over a crest, 12 spans a turn of degree
/// 2·`LEAN_CREST_CARRY_ORDER` + 1). Across it, each boundary piece is a quintic
/// fitted to its exact envelope samples and checked against the exact envelope
/// between them (`lean_fit_piece`), instead of the cubic through all of them.
/// Off, a wall has some 100 by 84 spans: a reader that integrates over its
/// spans pays their product.
fn lean_walls_on() -> bool {
    crate::switch!("BREP_SWEEP_LEAN_WALLS", true)
}

/// Derivatives the lean carry matches at each span's ends (degree 2m + 1, C^m
/// at the joints). Its error is r·(h/2)^(2m+2)/(2m+2)!: at m = 4 and eight
/// spans a turn, 2.4e-11·r.
const LEAN_CARRY_ORDER: usize = 4;

/// Spans of the lean carry a turn.
const LEAN_CARRY_PER_TURN: f64 = 8.0;

/// Derivatives the lean carry matches over a crest, where a thread's walls
/// keep 12 spans a turn: degree 7, whose error there is r·(h/2)^8/8! =
/// 5.5e-10·r. Every reading of a wall (its sections, classification, the
/// mass check) costs about half what it does at degree 9, and the degree-9
/// carry gains nothing over a crest: on a fine thread whose crests are sharp
/// the cut took twice as long at degree 9, its volume and area no nearer
/// their closed forms (within 6.5e-10 and 7.5e-10 of them, against 3.2e-10
/// and 2e-11 at degree 7).
const LEAN_CREST_CARRY_ORDER: usize = 3;

/// Derivatives the lean carry matches on `engine`'s walls.
fn lean_carry_order(engine: &Engine) -> usize {
    if engine.crest_gap {
        LEAN_CREST_CARRY_ORDER
    } else {
        LEAN_CARRY_ORDER
    }
}

/// How near (of the scale) the exact envelope a lean boundary piece passes at
/// the mid-points between its samples, where the cubic it replaces passes
/// further from it: a tenth of what `sample_band` holds that cubic to.
const LEAN_FIT_TOLERANCE: f64 = 1e-9;

fn refuse(what: &'static str, message: String) -> KernelRefusal {
    KernelRefusal::unsupported(KernelStage::Classify, what, format!("{SOLID_SWEEP_REFUSAL}: {message}"))
}

fn rotate(x: Vec3, origin: Vec3, axis: Vec3, angle: f64) -> Vec3 {
    origin.add(x.sub(origin).rotate_about(axis, angle))
}

impl ScrewStep {
    fn apply(&self, t: f64, x: Vec3, axis: Vec3) -> Vec3 {
        rotate(x, self.axis_origin, axis, self.turn * t).add(axis.scale(self.advance * t))
    }
    fn invert(&self, t: f64, x: Vec3, axis: Vec3) -> Vec3 {
        rotate(x.sub(axis.scale(self.advance * t)), self.axis_origin, axis, -self.turn * t)
    }
}

/// Orthonormal frame of the clip: (ex, ey, ez).
#[derive(Clone, Copy, Debug)]
struct Frame {
    origin: Vec3,
    ex: Vec3,
    ey: Vec3,
    ez: Vec3,
}

impl Frame {
    fn local(&self, x: Vec3) -> [f64; 3] {
        let d = x.sub(self.origin);
        [d.dot(self.ex), d.dot(self.ey), d.dot(self.ez)]
    }
    fn world(&self, p: [f64; 3]) -> Vec3 {
        self.origin
            .add(self.ex.scale(p[0]))
            .add(self.ey.scale(p[1]))
            .add(self.ez.scale(p[2]))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Class {
    /// Axial advance per radian of the screw, in the clip frame (nonzero).
    Screw(f64),
    Turn,
    Planar,
}

/// A tool-boundary source: a face patch over a 2D parameter box, or an edge
/// over a 1D parameter interval. `periodic` marks a parameter that wraps.
#[derive(Clone, Copy, Debug)]
enum Source {
    /// Revolved meridian piece `piece`, parameters (s ∈ [0,1], φ ∈ [0,2π)).
    RevolvedFace { piece: usize },
    /// Revolved meridian corner at the start of piece `piece`, parameter φ.
    RevolvedCorner { piece: usize },
    /// Prism outline piece `piece` carried through time: (s ∈ [0,1], t).
    PrismFace { piece: usize },
    /// Prism outline vertex at the start of piece `piece`, parameter t.
    PrismVertex { piece: usize },
    /// Prism outline piece `piece` at the motion's first (`end = false`) or last
    /// position, parameter s.
    PrismEnd { piece: usize, end: bool },
    /// Under a screw, at the tool's own place (the screw's reduction is invariant
    /// along it): side face of outline piece `piece`, (s ∈ [0,1], height).
    ScrewPrismSide { piece: usize },
    /// Under a screw: the upright edge at the start of piece `piece`, parameter height.
    ScrewPrismEdge { piece: usize },
    /// Under a screw: outline piece `piece` at the prism's low (`end = false`) or
    /// high end, parameter s. An end cap itself maps one-to-one into the reduced
    /// plane (polar coordinates at a fixed height), so only its rim can bound.
    ScrewPrismRim { piece: usize, end: bool },
    /// A bar's side on section curve `piece`, at its own place: (s ∈ [0,1], height).
    BarSide { piece: usize },
    /// A bar's upright edge at the start of section curve `piece`, parameter height.
    BarEdge { piece: usize },
    /// A bar's section curve `piece` at its low (`end = false`) or high end, parameter s.
    BarRim { piece: usize, end: bool },
}

struct Engine<'a> {
    tool: &'a SweptTool,
    motion: &'a SolidMotion,
    axes: Vec<Vec3>,
    frame: Frame,
    class: Class,
    clip: &'a SweepClip,
    /// The tool as a bar, where it is swept as one.
    bar: Option<crate::solid_sweep_bar::Bar>,
    /// The clip was narrowed to a crest level: below it some material is left.
    crest_gap: bool,
    sources: Vec<Source>,
    /// Per face source: its parameter grid (nu × nv) of reduced coordinates.
    grids: Vec<Option<Grid>>,
    /// Per source: its critical points of the level, as (level, o).
    critical: Vec<Vec<(f64, f64)>>,
    /// Per face source: the parameters of its critical points (tips), which
    /// seed the extremum Newton where the level's contour is smaller than a cell.
    critical_params: Vec<Vec<(f64, f64)>>,
    /// Per face source, beside each of `critical_params`: the levels a contour
    /// about that tip can hold without reaching a grid node (the range of the
    /// grid's levels about it, and the tip's own), or `None` for a fold or
    /// kink, which seeds at every level.
    critical_bands: Vec<Vec<Option<[f64; 2]>>>,
    /// Angular `o` (wraps at 2π) or not.
    angular: bool,
    /// Prism height (along its normal) the planar sources are evaluated at.
    prism_height: f64,
    scale: f64,
    /// `intervals_at` by level bits: the sampling revisits levels (a refined
    /// band keeps every level of the coarser one).
    cache: std::cell::RefCell<std::collections::HashMap<u64, Vec<Interval>>>,
    /// The motion ends where it began as a set (the plus wheel: one turn of the
    /// wheel, one and a half of the tool), so there are no end positions; piece
    /// `k` at the end continues as piece `wrap[k]` at the start.
    wrap: Option<Vec<usize>>,
    /// Per edge source (under `fast_levels_on`): its samples' parameters and
    /// levels, which do not depend on the level read.
    edge_samples: std::cell::RefCell<std::collections::HashMap<usize, std::rc::Rc<Vec<(f64, f64)>>>>,
    /// Debug counters: (levels evaluated, oracle calls, oracle steps, seconds in
    /// candidates, seconds in the oracle).
    counters: std::cell::Cell<(usize, usize, usize, f64, f64)>,
    /// The extremum Newton reads its residual exactly ([`extremum_jet_on`]).
    /// Under the check mode it starts off, so every reading answers as the
    /// plain one, and is flipped only to read a level the second way.
    jet: std::cell::Cell<bool>,
    /// The tool's own frame, as [`tool_frame`] reads it once.
    tool_frame: [Vec3; 3],
}

struct Grid {
    nu: usize,
    nv: usize,
    u: [f64; 2],
    v: [f64; 2],
    v_periodic: bool,
    values: Vec<(f64, f64)>,
    /// Its edges by the levels they span ([`level_edges_on`]), made on first use.
    edges: std::cell::OnceCell<EdgeIndex>,
}

/// A grid's edges binned by the levels they span. Edge ids run as the whole
/// scan meets them: those along v from each node row by row (`i · jmax + j`),
/// then those along u (`nu · jmax + i · nv + j`).
struct EdgeIndex {
    low: f64,
    width: f64,
    bins: Vec<Vec<u32>>,
}

impl EdgeIndex {
    const BINS: usize = 1024;

    /// The ids of every edge whose two levels hold `level` between them (with
    /// a margin), ascending; the caller's own test decides each.
    fn spanning(&self, level: f64) -> Vec<u32> {
        if self.bins.is_empty() || !level.is_finite() {
            return Vec::new();
        }
        let k = if self.width > 0.0 { ((level - self.low) / self.width).floor() } else { 0.0 };
        if !(k >= -1.0 && k <= Self::BINS as f64) {
            return Vec::new();
        }
        let k = (k.max(0.0) as usize).min(Self::BINS - 1);
        self.bins[k].clone()
    }
}

impl Grid {
    fn edges(&self) -> &EdgeIndex {
        self.edges.get_or_init(|| {
            let at = |i: usize, j: usize| self.values[i * self.nv + j % self.nv].0;
            let jmax = if self.v_periodic { self.nv } else { self.nv - 1 };
            let mut spans: Vec<(u32, f64, f64)> = Vec::with_capacity(2 * self.nu * self.nv);
            let mut push = |id: usize, a: f64, b: f64| {
                // An edge whose ends share a level, or carry no number, never crosses.
                if a != b && a.is_finite() && b.is_finite() {
                    spans.push((id as u32, a.min(b), a.max(b)));
                }
            };
            for i in 0..self.nu {
                for j in 0..jmax {
                    push(i * jmax + j, at(i, j), at(i, j + 1));
                }
            }
            for i in 0..self.nu.saturating_sub(1) {
                for j in 0..self.nv {
                    push(self.nu * jmax + i * self.nv + j, at(i, j), at(i + 1, j));
                }
            }
            if spans.is_empty() {
                return EdgeIndex { low: 0.0, width: 0.0, bins: Vec::new() };
            }
            let low = spans.iter().map(|s| s.1).fold(f64::INFINITY, f64::min);
            let high = spans.iter().map(|s| s.2).fold(f64::NEG_INFINITY, f64::max);
            let width = (high - low) / EdgeIndex::BINS as f64;
            // A margin well past where the scan's product test could read a
            // crossing outside an edge's levels (its product underflowing).
            let pad = (1e-9 * (high - low)).max(1e-150);
            let bin = |x: f64| -> usize {
                if width > 0.0 {
                    (((x - low) / width).floor().max(0.0) as usize).min(EdgeIndex::BINS - 1)
                } else {
                    0
                }
            };
            let mut bins = vec![Vec::new(); EdgeIndex::BINS];
            for &(id, lo, hi) in &spans {
                for k in bin(lo - pad)..=bin(hi + pad) {
                    bins[k].push(id);
                }
            }
            EdgeIndex { low, width, bins }
        })
    }
}

/// One interval of the region at a level, with the sources of its ends.
#[derive(Clone, Copy, Debug)]
struct Interval {
    lo: f64,
    hi: f64,
    lo_source: usize,
    hi_source: usize,
}

/// The switch for the level engine's walk speed about one line (default
/// on; `BREP_SWEEP_LINE_SPEED=0` restores the reach grown by every advance).
pub fn line_speed_on() -> bool {
    crate::switch!("BREP_SWEEP_LINE_SPEED", true)
}

/// The frame a tool's points are read in: a solid of revolution's axis and
/// its two radial directions (the radial one square to the axis), or a
/// prism's normal, its outline's first axis and the second (the normal
/// across the first). Zero for a bar.
fn tool_frame(tool: &SweptTool) -> [Vec3; 3] {
    match tool {
        SweptTool::Revolved { axis_direction, radial, .. } => {
            let axis = axis_direction.normalized_or(*axis_direction);
            let r0 = radial.sub(axis.scale(radial.dot(axis))).normalized_or(*radial);
            [axis, r0, axis.cross(r0)]
        }
        SweptTool::Prism { normal, x_axis, .. } => {
            let n = normal.normalized_or(*normal);
            let xa = x_axis.normalized_or(*x_axis);
            [n, xa, n.cross(xa)]
        }
        SweptTool::Bar { .. } => [Vec3::new(0.0, 0.0, 0.0); 3],
    }
}

fn wrap_pi(angle: f64) -> f64 {
    let wrapped = (angle + PI).rem_euclid(TAU) - PI;
    wrapped
}

impl<'a> Engine<'a> {
    fn motion_apply(&self, t: f64, x: Vec3) -> Vec3 {
        self.motion
            .steps
            .iter()
            .zip(&self.axes)
            .fold(x, |x, (step, axis)| step.apply(t, x, *axis))
    }

    fn motion_invert(&self, t: f64, x: Vec3) -> Vec3 {
        self.motion
            .steps
            .iter()
            .zip(&self.axes)
            .rev()
            .fold(x, |x, (step, axis)| step.invert(t, x, *axis))
    }

    /// Reduced coordinates of a clip-frame point.
    fn reduce(&self, p: [f64; 3]) -> (f64, f64) {
        let level = p[0].hypot(p[1]);
        match self.class {
            Class::Screw(c) => (level, p[1].atan2(p[0]) - p[2] / c),
            Class::Turn => (level, p[2]),
            Class::Planar => (level, p[1].atan2(p[0])),
        }
    }

    fn tool_signed_distance(&self, x: Vec3) -> f64 {
        if let Some(bar) = &self.bar {
            return bar.signed_distance(x);
        }
        match self.tool {
            SweptTool::Bar { .. } => f64::INFINITY,
            SweptTool::Revolved { axis_origin, meridian, .. } => {
                let [axis, _, _] = self.tool_frame;
                let d = x.sub(*axis_origin);
                let e = d.dot(axis);
                let radial = d.sub(axis.scale(e)).length();
                outline_signed_distance(meridian, [radial, e])
            }
            SweptTool::Prism { origin, outline, from, to, .. } => {
                let [n, xa, ya] = self.tool_frame;
                let d = x.sub(*origin);
                let h = d.dot(n);
                let planar = outline_signed_distance(outline, [d.dot(xa), d.dot(ya)]);
                planar.max(from - h).max(h - to)
            }
        }
    }

    /// The world point of a source at its parameters (at the tool's own place
    /// for revolved tools; carried by the motion for prisms).
    fn source_point(&self, source: Source, u: f64, v: f64) -> Vec3 {
        if let Some(bar) = &self.bar {
            match source {
                Source::BarSide { piece } => return bar.side(piece, u, v),
                Source::BarEdge { piece } => return bar.joint(piece, u),
                Source::BarRim { piece, end } => return bar.side(piece, u, if end { bar.to } else { bar.from }),
                _ => {}
            }
        }
        match (self.tool, source) {
            (SweptTool::Bar { origin, .. }, _) => *origin,
            (SweptTool::Revolved { axis_origin, meridian, .. }, _) => {
                let [axis, r0, r1] = self.tool_frame;
                let (m, phi) = match source {
                    Source::RevolvedFace { piece } => (meridian[piece].point(u), v),
                    Source::RevolvedCorner { piece } => (meridian[piece].point(0.0), u),
                    _ => unreachable!(),
                };
                axis_origin
                    .add(r0.scale(m[0] * phi.cos()))
                    .add(r1.scale(m[0] * phi.sin()))
                    .add(axis.scale(m[1]))
            }
            (SweptTool::Prism { origin, outline, from, to, .. }, _) => {
                let [n, xa, ya] = self.tool_frame;
                let at_own_place = match source {
                    Source::ScrewPrismSide { piece } => Some((outline[piece].point(u), v)),
                    Source::ScrewPrismEdge { piece } => Some((outline[piece].point(0.0), u)),
                    Source::ScrewPrismRim { piece, end } => Some((outline[piece].point(u), if end { *to } else { *from })),
                    _ => None,
                };
                if let Some((q, h)) = at_own_place {
                    return origin.add(xa.scale(q[0])).add(ya.scale(q[1])).add(n.scale(h));
                }
                let (q, t) = match source {
                    Source::PrismFace { piece } => (outline[piece].point(u), v),
                    Source::PrismVertex { piece } => (outline[piece].point(0.0), u),
                    Source::PrismEnd { piece, end } => (
                        outline[piece].point(u),
                        if end { self.motion.to } else { self.motion.from },
                    ),
                    _ => unreachable!(),
                };
                let x = origin
                    .add(xa.scale(q[0]))
                    .add(ya.scale(q[1]))
                    .add(n.scale(self.prism_height));
                self.motion_apply(t, x)
            }
        }
    }

    fn source_reduced(&self, source: Source, u: f64, v: f64) -> (f64, f64) {
        self.reduce(self.frame.local(self.source_point(source, u, v)))
    }

    /// A face source's world point and its derivatives along its two
    /// parameters, where they are read exactly (a solid of revolution's face, a
    /// prism's side at its own place or carried through the motion); `None` for
    /// a bar's side, whose caller differences instead.
    fn source_point_jet(&self, source: Source, u: f64, v: f64) -> Option<(Vec3, Vec3, Vec3)> {
        if let Some(bar) = &self.bar {
            // A bar's side at its own place (`BREP_SWEEP_BAR_JET`, default on; `=0` differences it).
            return match source {
                Source::BarSide { piece } if bar_jet_on() => bar.side_jet(piece, u, v),
                _ => None,
            };
        }
        // A solid of revolution's face: its point as `source_point` writes it
        // (the same products, to the bit), the trigonometry shared with the derivatives.
        if let (SweptTool::Revolved { axis_origin, meridian, .. }, Source::RevolvedFace { piece }) = (self.tool, source) {
            let [axis, r0, r1] = self.tool_frame;
            let (m, dm) = match meridian[piece] {
                OutlinePiece::Arc { centre, radius, start, end } => {
                    let angle = start + (end - start) * u;
                    let (sa, ca) = (angle.sin(), angle.cos());
                    let k = radius * (end - start);
                    ([centre[0] + radius * ca, centre[1] + radius * sa], [-k * sa, k * ca])
                }
                ref other => (other.point(u), other.tangent(u)),
            };
            let (sin, cos) = (v.sin(), v.cos());
            let point = axis_origin.add(r0.scale(m[0] * cos)).add(r1.scale(m[0] * sin)).add(axis.scale(m[1]));
            let du = r0.scale(dm[0] * cos).add(r1.scale(dm[0] * sin)).add(axis.scale(dm[1]));
            let dv = r0.scale(-m[0] * sin).add(r1.scale(m[0] * cos));
            return Some((point, du, dv));
        }
        let point = self.source_point(source, u, v);
        match (self.tool, source) {
            (SweptTool::Prism { outline, .. }, Source::ScrewPrismSide { piece }) => {
                let [n, xa, ya] = self.tool_frame;
                let dq = outline[piece].tangent(u);
                Some((point, xa.scale(dq[0]).add(ya.scale(dq[1])), n))
            }
            (SweptTool::Prism { origin, outline, .. }, Source::PrismFace { piece }) => {
                let [n, xa, ya] = self.tool_frame;
                let (q, dq) = (outline[piece].point(u), outline[piece].tangent(u));
                // Carried step by step: each turns the point and both derivatives,
                // and adds its own velocity to the derivative along time.
                let mut x = origin.add(xa.scale(q[0])).add(ya.scale(q[1])).add(n.scale(self.prism_height));
                let mut du = xa.scale(dq[0]).add(ya.scale(dq[1]));
                let mut dv = Vec3::new(0.0, 0.0, 0.0);
                for (step, axis) in self.motion.steps.iter().zip(&self.axes) {
                    let angle = step.turn * v;
                    let arm = x.sub(step.axis_origin).rotate_about(*axis, angle);
                    du = du.rotate_about(*axis, angle);
                    dv = dv.rotate_about(*axis, angle).add(axis.cross(arm).scale(step.turn)).add(axis.scale(step.advance));
                    x = step.apply(v, x, *axis);
                }
                Some((point, du, dv))
            }
            _ => None,
        }
    }

    /// The reduced coordinates of a face source and their derivatives along its
    /// two parameters: `(ℓ, (ℓᵤ, oᵤ), (ℓᵥ, oᵥ))` (the Newton's residual reads no
    /// `o`). The level is [`Self::source_reduced`]'s to the bit. `None` where the source is not read
    /// exactly, or the point lies within a hair of the clip's axis (where the
    /// polar coordinates have no derivative).
    fn source_reduced_jet(&self, source: Source, u: f64, v: f64) -> Option<(f64, (f64, f64), (f64, f64))> {
        let (point, du, dv) = self.source_point_jet(source, u, v)?;
        let p = self.frame.local(point);
        let level = p[0].hypot(p[1]);
        if !(level > 1e-9 * self.scale) {
            return None;
        }
        let along = |d: Vec3| -> (f64, f64) {
            let q = [d.dot(self.frame.ex), d.dot(self.frame.ey), d.dot(self.frame.ez)];
            let dl = (p[0] * q[0] + p[1] * q[1]) / level;
            let dangle = (p[0] * q[1] - p[1] * q[0]) / (level * level);
            let o = match self.class {
                Class::Screw(c) => dangle - q[2] / c,
                Class::Turn => q[2],
                Class::Planar => dangle,
            };
            (dl, o)
        };
        Some((level, along(du), along(dv)))
    }

    fn is_face(source: Source) -> bool {
        matches!(source, Source::RevolvedFace { .. } | Source::PrismFace { .. } | Source::ScrewPrismSide { .. } | Source::BarSide { .. })
    }

    /// Parameter domain of a source: (u range, v range, v periodic).
    fn domain(&self, source: Source) -> ([f64; 2], [f64; 2], bool) {
        let time = [self.motion.from, self.motion.to];
        match source {
            Source::RevolvedFace { .. } => ([0.0, 1.0], [0.0, TAU], true),
            Source::RevolvedCorner { .. } => ([0.0, TAU], [0.0, 0.0], false),
            Source::PrismFace { .. } => ([0.0, 1.0], time, false),
            Source::PrismVertex { .. } => (time, [0.0, 0.0], false),
            Source::PrismEnd { .. } => ([0.0, 1.0], [0.0, 0.0], false),
            Source::ScrewPrismSide { .. } => ([0.0, 1.0], self.prism_extent(), false),
            Source::ScrewPrismEdge { .. } => (self.prism_extent(), [0.0, 0.0], false),
            Source::ScrewPrismRim { .. } => ([0.0, 1.0], [0.0, 0.0], false),
            Source::BarSide { .. } => ([0.0, 1.0], self.prism_extent(), false),
            Source::BarEdge { .. } => (self.prism_extent(), [0.0, 0.0], false),
            Source::BarRim { .. } => ([0.0, 1.0], [0.0, 0.0], false),
        }
    }

    fn prism_extent(&self) -> [f64; 2] {
        if let Some(bar) = &self.bar {
            return [bar.from, bar.to];
        }
        match self.tool {
            SweptTool::Bar { from, to, .. } => [*from, *to],
            SweptTool::Prism { from, to, .. } => [*from, *to],
            SweptTool::Revolved { .. } => [0.0, 0.0],
        }
    }

    /// Is the face's first parameter periodic (a full circle in the meridian or
    /// outline, which has no corner to bound it)?
    fn u_periodic(&self, source: Source) -> bool {
        match (self.tool, source) {
            (_, Source::BarSide { .. }) => self.bar.as_ref().is_some_and(|bar| bar.periodic),
            (SweptTool::Revolved { meridian, .. }, Source::RevolvedFace { piece }) => meridian[piece].is_full_circle(),
            (SweptTool::Prism { outline, .. }, Source::PrismFace { piece } | Source::ScrewPrismSide { piece }) => outline[piece].is_full_circle(),
            _ => false,
        }
    }

    /// Is an edge source a closed curve in its parameter (a revolved corner's
    /// circle about the tool's axis, a whole circle of a prism's outline)? A
    /// bar's rim is left out: its spline is not read past its ends.
    fn edge_periodic(&self, source: Source) -> bool {
        match (self.tool, source) {
            (_, Source::RevolvedCorner { .. }) => true,
            (SweptTool::Prism { outline, .. }, Source::PrismEnd { piece, .. } | Source::ScrewPrismRim { piece, .. }) => outline[piece].is_full_circle(),
            _ => false,
        }
    }

    fn o_difference(&self, a: f64, b: f64) -> f64 {
        if self.angular {
            wrap_pi(a - b)
        } else {
            a - b
        }
    }

    /// Newton on {ℓ = level, det(∇o, ∇ℓ) = 0} over a face source.
    fn face_extremum(&self, source: Source, level: f64, mut u: f64, mut v: f64) -> Option<(f64, f64, f64)> {
        let (ur, vr, periodic) = self.domain(source);
        let hu = 1e-6 * (ur[1] - ur[0]).max(1e-3);
        let hv = 1e-6 * (vr[1] - vr[0]).max(1e-3);
        let jet = self.jet.get();
        if extremum_jet_check_on() {
            jet_check_residual(self, source, level, u, v, hu, hv);
        }
        let residual = |u: f64, v: f64| -> [f64; 2] {
            if jet {
                if let Some((l, (lu, ou), (lv, ov))) = self.source_reduced_jet(source, u, v) {
                    let norm = lu.hypot(lv);
                    if norm >= JET_GRADIENT_FLOOR * self.scale {
                        return [l - level, (ou * lv - ov * lu) / norm];
                    }
                }
            }
            let (l, o) = self.source_reduced(source, u, v);
            let (lu1, ou1) = self.source_reduced(source, u + hu, v);
            let (lu0, ou0) = self.source_reduced(source, u - hu, v);
            let (lv1, ov1) = self.source_reduced(source, u, v + hv);
            let (lv0, ov0) = self.source_reduced(source, u, v - hv);
            let (lu, lv) = ((lu1 - lu0) / (2.0 * hu), (lv1 - lv0) / (2.0 * hv));
            let ou = self.o_difference(ou1, ou0) / (2.0 * hu);
            let ov = self.o_difference(ov1, ov0) / (2.0 * hv);
            // det scaled by the level's gradient so its size is that of ∇o.
            let norm = lu.hypot(lv).max(1e-300);
            let _ = o;
            [l - level, (ou * lv - ov * lu) / norm]
        };
        let mut f = residual(u, v);
        // Under `fast_levels_on`, stop once the residual is far inside what
        // is accepted below (1e-10 of the scale, 1e-6): past that the
        // differenced Jacobian is noise, and the line search only fails.
        let settled = |f: [f64; 2]| fast_levels_on() && f[0].abs() <= 1e-13 * self.scale && f[1].abs() <= 1e-10;
        for _ in 0..60 {
            if settled(f) {
                break;
            }
            let (du_step, dv_step) = (hu * 10.0, hv * 10.0);
            let fu1 = residual(u + du_step, v);
            let fu0 = residual(u - du_step, v);
            let fv1 = residual(u, v + dv_step);
            let fv0 = residual(u, v - dv_step);
            let j = [
                [(fu1[0] - fu0[0]) / (2.0 * du_step), (fv1[0] - fv0[0]) / (2.0 * dv_step)],
                [(fu1[1] - fu0[1]) / (2.0 * du_step), (fv1[1] - fv0[1]) / (2.0 * dv_step)],
            ];
            let det = j[0][0] * j[1][1] - j[0][1] * j[1][0];
            if !det.is_finite() || det.abs() < 1e-300 {
                return None;
            }
            let du = -(f[0] * j[1][1] - f[1] * j[0][1]) / det;
            let dv = -(j[0][0] * f[1] - j[1][0] * f[0]) / det;
            let norm0 = f[0].hypot(f[1]);
            let mut step = 1.0;
            let mut accepted = false;
            while step > 1e-4 {
                let (nu, nv) = (u + step * du, v + step * dv);
                let candidate = residual(nu, nv);
                if candidate[0].hypot(candidate[1]) < norm0 || norm0 < 1e-14 * self.scale {
                    u = nu;
                    v = nv;
                    f = candidate;
                    accepted = true;
                    break;
                }
                step *= 0.5;
            }
            if !accepted {
                break;
            }
            if (du * step).abs() < 1e-15 * (ur[1] - ur[0]) && (dv * step).abs() < 1e-15 * (vr[1] - vr[0]).max(1.0) {
                break;
            }
        }
        if periodic {
            v = vr[0] + (v - vr[0]).rem_euclid(vr[1] - vr[0]);
        }
        if self.u_periodic(source) {
            u = ur[0] + (u - ur[0]).rem_euclid(ur[1] - ur[0]);
        }
        let tolerance = 1e-9;
        if u < ur[0] - tolerance || u > ur[1] + tolerance || (!periodic && (v < vr[0] - tolerance || v > vr[1] + tolerance)) {
            return None;
        }
        if f[0].abs() > 1e-10 * self.scale || f[1].abs() > 1e-6 {
            return None;
        }
        let (l, o) = self.source_reduced(source, u.clamp(ur[0], ur[1]), v);
        Some((l, o, u))
    }

    fn build_grid(&self, source: Source) -> Grid {
        let (u, v, v_periodic) = self.domain(source);
        let (nu, nv) = match source {
            Source::RevolvedFace { .. } => (64, 256),
            Source::ScrewPrismSide { .. } => (64, 64),
            Source::BarSide { .. } => (128, 64),
            _ => {
                let turn = self
                    .motion
                    .steps
                    .iter()
                    .map(|step| step.turn.abs())
                    .fold(0.0, f64::max)
                    * (self.motion.to - self.motion.from).abs();
                (48, ((turn * 128.0) as usize).clamp(256, 4096))
            }
        };
        let mut values = Vec::with_capacity(nu * nv);
        for i in 0..nu {
            let uu = u[0] + (u[1] - u[0]) * i as f64 / (nu - 1) as f64;
            for j in 0..nv {
                let vv = if v_periodic {
                    v[0] + (v[1] - v[0]) * j as f64 / nv as f64
                } else {
                    v[0] + (v[1] - v[0]) * j as f64 / (nv - 1) as f64
                };
                values.push(self.source_reduced(source, uu, vv));
            }
        }
        Grid { nu, nv, u, v, v_periodic, values, edges: std::cell::OnceCell::new() }
    }

    fn grid_param(grid: &Grid, i: usize, j: usize) -> (f64, f64) {
        let u = grid.u[0] + (grid.u[1] - grid.u[0]) * i as f64 / (grid.nu - 1) as f64;
        let v = if grid.v_periodic {
            grid.v[0] + (grid.v[1] - grid.v[0]) * j as f64 / grid.nv as f64
        } else {
            grid.v[0] + (grid.v[1] - grid.v[0]) * j as f64 / (grid.nv - 1) as f64
        };
        (u, v)
    }

    /// Candidates of one source at a level: (o, source index).
    fn source_candidates(&self, index: usize, level: f64, out: &mut Vec<(f64, usize)>) {
        let gated = seed_bands_on();
        let source = self.sources[index];
        if Self::is_face(source) {
            let grid = self.grids[index].as_ref().expect("face grid");
            // Crossings of the level along grid edges, then seeds where o is a
            // local extremum among the crossings of neighbouring cells.
            let at = |i: usize, j: usize| grid.values[i * grid.nv + j % grid.nv];
            let jmax = if grid.v_periodic { grid.nv } else { grid.nv - 1 };
            let mut crossings: Vec<(usize, usize, f64, f64, f64)> = Vec::new();
            // The crossing of the edge from node (i, j) along v, or along u.
            let along_v = |crossings: &mut Vec<(usize, usize, f64, f64, f64)>, i: usize, j: usize| {
                let a = at(i, j);
                let b = at(i, j + 1);
                if (a.0 - level) * (b.0 - level) <= 0.0 && a.0 != b.0 {
                    let w = (level - a.0) / (b.0 - a.0);
                    let o = a.1 + self.o_difference(b.1, a.1) * w;
                    let (u, v0) = Self::grid_param(grid, i, j);
                    let (_, v1) = Self::grid_param(grid, i, j + 1);
                    let v1 = if grid.v_periodic && j + 1 == grid.nv { grid.v[1] } else { v1 };
                    crossings.push((i, j, o, u, v0 + (v1 - v0) * w));
                }
            };
            let along_u = |crossings: &mut Vec<(usize, usize, f64, f64, f64)>, i: usize, j: usize| {
                let a = at(i, j);
                let b = at(i + 1, j);
                if (a.0 - level) * (b.0 - level) <= 0.0 && a.0 != b.0 {
                    let w = (level - a.0) / (b.0 - a.0);
                    let o = a.1 + self.o_difference(b.1, a.1) * w;
                    let (u0, v) = Self::grid_param(grid, i, j);
                    let (u1, _) = Self::grid_param(grid, i + 1, j);
                    crossings.push((i, j, o, u0 + (u1 - u0) * w, v));
                }
            };
            if level_edges_on() {
                // Only the edges whose levels span this one, in the order the
                // whole scan below meets them.
                for id in grid.edges().spanning(level) {
                    let id = id as usize;
                    if id < grid.nu * jmax {
                        along_v(&mut crossings, id / jmax, id % jmax);
                    } else {
                        let id = id - grid.nu * jmax;
                        along_u(&mut crossings, id / grid.nv, id % grid.nv);
                    }
                }
            } else {
                for i in 0..grid.nu {
                    for j in 0..jmax {
                        along_v(&mut crossings, i, j);
                    }
                }
                for i in 0..grid.nu.saturating_sub(1) {
                    for j in 0..grid.nv {
                        along_u(&mut crossings, i, j);
                    }
                }
            }
            let mut found: Vec<(f64, f64, f64)> = Vec::new();
            let push = |found: &mut Vec<(f64, f64, f64)>, result: Option<(f64, f64, f64)>| {
                if let Some((_, o_new, u_new)) = result {
                    if !found
                        .iter()
                        .any(|&(o_old, u_old, _)| self.o_difference(o_old, o_new).abs() < 1e-11 && (u_old - u_new).abs() < 1e-6)
                    {
                        found.push((o_new, u_new, 0.0));
                    }
                }
            };
            // Near a tip the contour can be smaller than a cell: seed from the
            // tip itself, pushed off it in four directions.
            if let Some(params) = self.critical_params.get(index) {
                let (ur, vr, _) = self.domain(source);
                let bands = self.critical_bands.get(index);
                let pad = 1e-9 * self.scale;
                for (k, &(u, v)) in params.iter().enumerate() {
                    if gated {
                        if let Some(Some([low, high])) = bands.and_then(|bands| bands.get(k)) {
                            if level < low - pad || level > high + pad {
                                continue;
                            }
                        }
                    }
                    for (du, dv) in [(1.0, 0.0), (-1.0, 0.0), (0.0, 1.0), (0.0, -1.0)] {
                        let (su, sv) = (u + du * 1e-3 * (ur[1] - ur[0]), v + dv * 1e-3 * (vr[1] - vr[0]));
                        push(&mut found, self.face_extremum(source, level, su, sv));
                    }
                }
            }
            let mut buckets: std::collections::HashMap<(usize, usize), Vec<usize>> = std::collections::HashMap::new();
            for (k, &(i, j, _, _, _)) in crossings.iter().enumerate() {
                buckets.entry((i, j)).or_default().push(k);
            }
            for (k, &(i, j, o, u, v)) in crossings.iter().enumerate() {
                let mut is_max = true;
                let mut is_min = true;
                let mut neighbours = Vec::new();
                for di in [-1i64, 0, 1] {
                    for dj in [-1i64, 0, 1] {
                        let i2 = i as i64 + di;
                        if i2 < 0 {
                            continue;
                        }
                        let j2 = j as i64 + dj;
                        let j2 = if grid.v_periodic { j2.rem_euclid(grid.nv as i64) } else { j2 };
                        if j2 < 0 {
                            continue;
                        }
                        if let Some(list) = buckets.get(&(i2 as usize, j2 as usize)) {
                            neighbours.extend(list.iter().copied());
                        }
                    }
                }
                for m in neighbours {
                    if m == k {
                        continue;
                    }
                    let o2 = crossings[m].2;
                    {
                        let d = self.o_difference(o2, o);
                        if d > 0.0 {
                            is_max = false;
                        }
                        if d < 0.0 {
                            is_min = false;
                        }
                    }
                }
                if !(is_max || is_min) {
                    continue;
                }
                push(&mut found, self.face_extremum(source, level, u, v));
            }
            out.extend(found.into_iter().map(|(o, _, _)| (o, index)));
        } else {
            let (range, _, _) = self.domain(source);
            let periodic = matches!(source, Source::RevolvedCorner { .. });
            let n = match source {
                Source::RevolvedCorner { .. }
                | Source::PrismEnd { .. }
                | Source::ScrewPrismEdge { .. }
                | Source::ScrewPrismRim { .. }
                | Source::BarEdge { .. }
                | Source::BarRim { .. } => 1024,
                _ => self.grids_len_for_time(),
            };
            let _ = periodic;
            // The uniform samples, with the curve's own level extrema merged in:
            // near a tip the two roots of `ℓ = ℓ₀` fall either side of the extremum,
            // closer than any fixed step, and would be missed together.
            let table = || -> Vec<(f64, f64)> {
                let mut samples: Vec<f64> = (0..=n).map(|k| range[0] + (range[1] - range[0]) * k as f64 / n as f64).collect();
                if let Some(extra) = self.critical_params.get(index) {
                    samples.extend(extra.iter().map(|p| p.0).filter(|t| *t > range[0] && *t < range[1]));
                    samples.sort_by(|a, b| a.total_cmp(b));
                }
                samples.into_iter().map(|p| (p, self.source_reduced(source, p, 0.0).0)).collect()
            };
            // The samples' levels do not depend on the level read: once, where on.
            let table = if fast_levels_on() {
                let cached = self.edge_samples.borrow().get(&index).cloned();
                match cached {
                    Some(t) => t,
                    None => {
                        let t = std::rc::Rc::new(table());
                        self.edge_samples.borrow_mut().insert(index, t.clone());
                        t
                    }
                }
            } else {
                std::rc::Rc::new(table())
            };
            let samples: Vec<f64> = table.iter().map(|x| x.0).collect();
            let mut previous = table[0].1 - level;
            for k in 1..samples.len() {
                let p = samples[k];
                let value = table[k].1 - level;
                if previous == 0.0 {
                    // A root exactly on the sample (a band's end level on the
                    // curve's own end): bisecting from a zero walks to the far
                    // end of the bracket, a whole sample step away.
                    out.push((self.source_reduced(source, samples[k - 1], 0.0).1, index));
                } else if previous * value < 0.0 {
                    let (mut a, mut b) = (samples[k - 1], p);
                    let fa0 = previous;
                    for _ in 0..200 {
                        let m = 0.5 * (a + b);
                        let fm = self.source_reduced(source, m, 0.0).0 - level;
                        if (fm < 0.0) == (fa0 < 0.0) && fm != 0.0 {
                            a = m;
                        } else {
                            b = m;
                        }
                        if (b - a).abs() < 1e-15 * (range[1] - range[0]).abs().max(1.0) {
                            break;
                        }
                    }
                    let (_, o) = self.source_reduced(source, 0.5 * (a + b), 0.0);
                    out.push((o, index));
                }
                previous = value;
            }
            if previous == 0.0 {
                let last = *samples.last().expect("nonempty");
                out.push((self.source_reduced(source, last, 0.0).1, index));
            }
        }
    }

    fn grids_len_for_time(&self) -> usize {
        let turn = self
            .motion
            .steps
            .iter()
            .map(|step| step.turn.abs())
            .fold(0.0, f64::max)
            * (self.motion.to - self.motion.from).abs();
        ((turn * 256.0) as usize).clamp(1024, 8192)
    }

    /// The clip-frame point a reduced coordinate is tested at.
    fn lift(&self, level: f64, o: f64) -> [f64; 3] {
        let axial = 0.5 * (self.clip.axial[0] + self.clip.axial[1]);
        match self.class {
            Class::Screw(c) => {
                let alpha = o + axial / c;
                [level * alpha.cos(), level * alpha.sin(), axial]
            }
            Class::Turn => {
                let theta = self.clip.angle.map(|a| 0.5 * (a[0] + a[1])).unwrap_or(0.0);
                [level * theta.cos(), level * theta.sin(), o]
            }
            Class::Planar => [level * o.cos(), level * o.sin(), axial],
        }
    }

    /// Is the reduced point inside the sweep: does the point's preimage under
    /// the motion meet the tool for some time in the range?
    ///
    /// Walked in time by the tool's signed distance: it bounds how far the
    /// preimage is from the tool, and the preimage moves no faster than
    /// `speed_bound`, so no time within `distance / speed` of the current one can
    /// be inside. The walk is exact for the tool's own distance (a lower bound for
    /// a prism, which is conservative), and the floor on the step only stops a
    /// grazing walk from creeping.
    fn removed(&self, level: f64, o: f64) -> bool {
        let x = self.frame.world(self.lift(level, o));
        let (t0, t1) = (self.motion.from, self.motion.to);
        let speed = self.speed_bound(x);
        // The floor only keeps a grazing walk from creeping; a coarse floor
        // jumps over a shallow pass of the tool (1e-5 of the plus wheel's range
        // is 0.02 mm of travel, and read a 4e-3 mm sliver of its tooth space as
        // material). A walk still grazing after `cap` steps is on the boundary.
        let floor = (t1 - t0) * 1e-8;
        let cap = 200_000usize;
        let touching = 1e-10 * self.scale;
        let clock = web_time::Instant::now();
        let mut t = t0;
        let mut steps = 0usize;
        let inside = loop {
            steps += 1;
            let distance = self.tool_signed_distance(self.motion_invert(t, x));
            if distance <= touching || steps > cap {
                break true;
            }
            if t >= t1 {
                break false;
            }
            t = (t + (distance / speed).max(floor)).min(t1);
        };
        let mut c = self.counters.get();
        c.1 += 1;
        c.2 += steps;
        c.4 += clock.elapsed().as_secs_f64();
        self.counters.set(c);
        inside
    }

    /// An upper bound on how fast the preimage `M(t)⁻¹ x` moves per unit `t`.
    fn speed_bound(&self, x: Vec3) -> f64 {
        // Steps about one line commute and keep a point's distance d to it:
        // the preimage moves at most Σ|turn|·d + Σ|advance| (a slide along
        // the line carries a point no further from it).
        if let Some(d) = self.line_distance(x) {
            let turning: f64 = self.motion.steps.iter().map(|step| step.turn.abs()).sum();
            let sliding: f64 = self.motion.steps.iter().map(|step| step.advance.abs()).sum();
            return ((turning * d + sliding) * (1.0 + 1e-12)).max(1e-300);
        }
        let centre = self.frame.origin;
        let span = self.motion.from.abs().max(self.motion.to.abs());
        let mut reach = x.sub(centre).length();
        for step in &self.motion.steps {
            reach += 2.0 * step.axis_origin.sub(centre).length() + step.advance.abs() * span;
        }
        let speed: f64 = self
            .motion
            .steps
            .iter()
            .map(|step| step.turn.abs() * (reach + step.axis_origin.sub(centre).length()) + step.advance.abs())
            .sum();
        speed.max(1e-300)
    }

    /// The distance from `x` to the line every step turns about and slides
    /// along, where there is one (behind `BREP_SWEEP_LINE_SPEED`).
    fn line_distance(&self, x: Vec3) -> Option<f64> {
        let (first, axis) = (self.motion.steps.first()?, *self.axes.first()?);
        let tolerance = 1e-12 * self.scale.max(1e-300);
        let on_line = |p: Vec3| p.sub(first.axis_origin).cross(axis).length() <= tolerance;
        let one = self.motion.steps.iter().zip(&self.axes).all(|(step, a)| a.cross(axis).length() <= 1e-12 && on_line(step.axis_origin));
        if !(one && line_speed_on()) {
            return None;
        }
        Some(x.sub(first.axis_origin).cross(axis).length())
    }

    /// The region's intervals at a level, sorted by `lo` (angular: `lo` in
    /// [0, 2π), `hi` may exceed 2π).
    fn intervals_at(&self, level: f64) -> Result<Vec<Interval>, KernelRefusal> {
        if let Some(hit) = self.cache.borrow().get(&level.to_bits()) {
            return Ok(hit.clone());
        }
        let clock = web_time::Instant::now();
        let before = self.counters.get();
        let intervals = if extremum_jet_check_on() { self.intervals_checked(level)? } else { self.intervals_uncached(level)? };
        if clock.elapsed().as_secs_f64() > 0.5 && brep_geometry::env_read::var("BREP_DEBUG_SOLID_SWEEP").is_ok() {
            let after = self.counters.get();
            eprintln!(
                "  slow level {level:.12}: {:.2}s, candidates {:.2}s, oracle calls {} steps {} ({:.2}s), {} intervals",
                clock.elapsed().as_secs_f64(),
                after.3 - before.3,
                after.1 - before.1,
                after.2 - before.2,
                after.4 - before.4,
                intervals.len()
            );
        }
        self.cache.borrow_mut().insert(level.to_bits(), intervals.clone());
        Ok(intervals)
    }

    /// The check mode of [`extremum_jet_on`]: the level read both ways, the
    /// two compared (same intervals from the same sources, ends within
    /// `JET_CHECK_BAR` of the scale), the differenced reading answered.
    fn intervals_checked(&self, level: f64) -> Result<Vec<Interval>, KernelRefusal> {
        let kept = self.jet.get();
        self.jet.set(false);
        let plain = self.intervals_uncached(level);
        self.jet.set(true);
        let exact = self.intervals_uncached(level);
        self.jet.set(kept);
        let (plain, exact) = match (plain, exact) {
            (Ok(a), Ok(b)) => (a, b),
            (plain, exact) => {
                if plain.is_ok() != exact.is_ok() {
                    jet_check_record(|stats| stats.mismatches += 1);
                    if brep_geometry::env_read::var("BREP_DEBUG_SOLID_SWEEP").is_ok() {
                        eprintln!("extremum jet check: level {level}: refusal differs ({} / {})", plain.is_ok(), exact.is_ok());
                    }
                }
                return plain;
            }
        };
        let length = |d: f64| if self.angular { d.abs() * level } else { d.abs() };
        // An interval narrower than the bar is a reading of the region's edge
        // (the rim of a cone 6e-13 inside its reach holds one 1.2e-12 wide): both
        // readings agree with it there or not.
        let wide = |list: &[Interval]| -> Vec<Interval> {
            list.iter().copied().filter(|x| length(self.o_difference(x.hi, x.lo)) > JET_CHECK_BAR * self.scale).collect()
        };
        let (plain_wide, exact_wide) = (wide(&plain), wide(&exact));
        // Ends compared by value: two sources meeting at one end (a tie the
        // sort settles either way) name it differently and are the same end.
        let worst = if plain_wide.len() == exact_wide.len() {
            plain_wide
                .iter()
                .zip(&exact_wide)
                .map(|(a, b)| length(self.o_difference(a.lo, b.lo)).max(length(self.o_difference(a.hi, b.hi))))
                .fold(0.0, f64::max)
        } else {
            f64::INFINITY
        };
        let bad = worst > JET_CHECK_BAR * self.scale;
        // The same ends, named by other sources (the events read the names).
        let relabelled = !bad && plain_wide.iter().zip(&exact_wide).any(|(a, b)| a.lo_source != b.lo_source || a.hi_source != b.hi_source);
        // Within a hair of a source's critical level a contour closes on its
        // tip: its ends move as the root of the level's distance there, and the
        // two readings part by far more than their residuals do.
        let near_tip = self.critical.iter().flatten().any(|c| (c.0 - level).abs() <= JET_CHECK_TIP * self.scale);
        jet_check_record(|stats| {
            stats.levels += 1;
            stats.relabelled += relabelled as usize;
            if bad {
                if near_tip {
                    stats.near_tip += 1;
                } else {
                    stats.mismatches += 1;
                }
            }
            if near_tip && worst.is_finite() {
                stats.worst_tip = stats.worst_tip.max(worst / self.scale);
            } else if near_tip {
                stats.tip_counts += 1;
            } else if worst.is_finite() {
                stats.worst_end = stats.worst_end.max(worst / self.scale);
            }
        });
        if bad && brep_geometry::env_read::var("BREP_DEBUG_SOLID_SWEEP").is_ok() {
            eprintln!("extremum jet check: level {level} (near a tip: {near_tip}): {plain:?} vs {exact:?}");
        }
        Ok(plain)
    }

    fn intervals_uncached(&self, level: f64) -> Result<Vec<Interval>, KernelRefusal> {
        let clock = web_time::Instant::now();
        let mut candidates = Vec::new();
        for index in 0..self.sources.len() {
            self.source_candidates(index, level, &mut candidates);
        }
        let mut c = self.counters.get();
        c.0 += 1;
        c.3 += clock.elapsed().as_secs_f64();
        self.counters.set(c);
        if self.angular {
            for candidate in &mut candidates {
                candidate.0 = candidate.0.rem_euclid(TAU);
            }
        }
        candidates.sort_by(|a, b| a.0.total_cmp(&b.0));
        candidates.dedup_by(|b, a| (b.0 - a.0).abs() < 1e-12);
        if candidates.is_empty() {
            let probes = 64;
            let (base, span) = if self.angular { (0.0, TAU) } else { (-self.scale * 4.0, self.scale * 8.0) };
            if (0..probes).all(|k| self.removed(level, base + span * (k as f64 + 0.5) / probes as f64)) {
                return Err(refuse(
                    "whole_level",
                    format!("{WHOLE_LEVEL} {level}, which this construction does not build"),
                ));
            }
            return Ok(Vec::new());
        }
        let n = candidates.len();
        let gaps = if self.angular { n } else { n - 1 };
        let mut removed = Vec::with_capacity(gaps);
        for k in 0..gaps {
            let a = candidates[k].0;
            let b = if k + 1 < n { candidates[k + 1].0 } else { candidates[0].0 + TAU };
            // A gap far below any feature is the two ends of one boundary
            // point; its middle is on the boundary, where the oracle can only
            // graze. It joins whatever is on either side.
            if (b - a) * level.max(1.0) < 1e-9 * self.scale {
                removed.push(true);
                continue;
            }
            removed.push(self.removed(level, 0.5 * (a + b)));
        }
        let mut intervals = Vec::new();
        // Below a crest some material is left, however narrow: the widest gap,
        // which the oracle can no longer see inside.
        if self.crest_gap && self.angular && removed.iter().all(|r| *r) {
            let width = |k: usize| if k + 1 < n { candidates[k + 1].0 - candidates[k].0 } else { candidates[0].0 + TAU - candidates[k].0 };
            if let Some(widest) = (0..gaps).max_by(|&a, &b| width(a).total_cmp(&width(b))) {
                removed[widest] = false;
            }
        }
        if self.angular && removed.iter().all(|r| *r) {
            return Err(refuse(
                "whole_level",
                format!("{WHOLE_LEVEL} {level}, which this construction does not build"),
            ));
        }
        // Start the walk after a material gap so a run never straddles the start.
        let start = if self.angular {
            removed.iter().position(|r| !r).map(|k| (k + 1) % n).unwrap_or(0)
        } else {
            0
        };
        let mut k = 0;
        while k < gaps {
            let g = (start + k) % n.max(1);
            if !removed[g] {
                k += 1;
                continue;
            }
            let first = g;
            let mut last = g;
            while k + 1 < gaps && removed[(start + k + 1) % n] {
                k += 1;
                last = (start + k) % n;
            }
            let lo = candidates[first];
            let hi_index = (last + 1) % n;
            let hi = candidates[hi_index];
            let mut hi_value = hi.0;
            if self.angular && hi_value <= lo.0 {
                hi_value += TAU;
            }
            intervals.push(Interval {
                lo: lo.0,
                hi: hi_value,
                lo_source: lo.1,
                hi_source: hi.1,
            });
            k += 1;
        }
        intervals.sort_by(|a, b| a.lo.total_cmp(&b.lo));
        Ok(intervals)
    }

    /// Critical points of the level over a source (tips and plateaus).
    /// The face's characteristic function: `det(∇o, ∇ℓ) / |∇ℓ|`, zero where
    /// the face's image turns back (its envelope), and the level there.
    fn characteristic(&self, source: Source, u: f64, v: f64) -> (f64, f64) {
        let (ur, vr, _) = self.domain(source);
        let hu = 1e-6 * (ur[1] - ur[0]).max(1e-3);
        let hv = 1e-6 * (vr[1] - vr[0]).max(1e-3);
        let (l, _) = self.source_reduced(source, u, v);
        let (lu1, ou1) = self.source_reduced(source, u + hu, v);
        let (lu0, ou0) = self.source_reduced(source, u - hu, v);
        let (lv1, ov1) = self.source_reduced(source, u, v + hv);
        let (lv0, ov0) = self.source_reduced(source, u, v - hv);
        let (lu, lv) = ((lu1 - lu0) / (2.0 * hu), (lv1 - lv0) / (2.0 * hv));
        let ou = self.o_difference(ou1, ou0) / (2.0 * hu);
        let ov = self.o_difference(ov1, ov0) / (2.0 * hv);
        ((ou * lv - ov * lu) / lu.hypot(lv).max(1e-300), l)
    }

    /// FOLDS and KINKS of a face, recorded as its critical points so events snap
    /// to them and band ends read them exactly:
    /// - a FOLD is where the level is extremal along the face's own envelope
    ///   (`D = 0`): two extrema of `o` on one level contour annihilate there
    ///   (the plus wheel's lobes merging at ρ = 20, the tip of its arm's flat
    ///   end). Newton on {D = 0, ℓ_u·D_v − ℓ_v·D_u = 0}, seeded where the level
    ///   is locally extremal among the grid's crossings of D = 0.
    /// - a KINK is where the envelope runs into the face's own boundary and the
    ///   boundary's edge takes over: roots of D along each non-periodic side.
    fn folds_and_kinks(&self, source: Source, grid: &Grid, out: &mut Vec<(f64, f64)>, params: &mut Vec<(f64, f64)>) {
        let (ur, vr, v_periodic) = self.domain(source);
        let u_periodic = self.u_periodic(source);
        let (nu, nv) = (grid.nu, grid.nv);
        let mut d = vec![0.0; nu * nv];
        for i in 0..nu {
            for j in 0..nv {
                let (u, v) = Self::grid_param(grid, i, j);
                d[i * nv + j] = self.characteristic(source, u, v).0;
            }
        }
        // Crossings of D = 0 along grid edges: (i, j, u, v, level).
        let mut crossings: Vec<(usize, usize, f64, f64, f64)> = Vec::new();
        let jmax = if v_periodic { nv } else { nv - 1 };
        for i in 0..nu {
            for j in 0..jmax {
                let (a, b) = (d[i * nv + j], d[i * nv + (j + 1) % nv]);
                if a * b < 0.0 {
                    let w = a / (a - b);
                    let (u, v0) = Self::grid_param(grid, i, j);
                    let (_, v1) = Self::grid_param(grid, i, j + 1);
                    let v1 = if v_periodic && j + 1 == nv { vr[1] } else { v1 };
                    let v = v0 + (v1 - v0) * w;
                    crossings.push((i, j, u, v, self.source_reduced(source, u, v).0));
                }
            }
        }
        for i in 0..nu - 1 {
            for j in 0..nv {
                let (a, b) = (d[i * nv + j], d[(i + 1) * nv + j]);
                if a * b < 0.0 {
                    let w = a / (a - b);
                    let (u0, v) = Self::grid_param(grid, i, j);
                    let (u1, _) = Self::grid_param(grid, i + 1, j);
                    let u = u0 + (u1 - u0) * w;
                    crossings.push((i, j, u, v, self.source_reduced(source, u, v).0));
                }
            }
        }
        let mut buckets: std::collections::HashMap<(usize, usize), Vec<usize>> = std::collections::HashMap::new();
        for (k, c) in crossings.iter().enumerate() {
            buckets.entry((c.0, c.1)).or_default().push(k);
        }
        let ku = 1e-4 * (ur[1] - ur[0]);
        let kv = 1e-4 * (vr[1] - vr[0]);
        let fold = |u: f64, v: f64| -> [f64; 2] {
            let (dd, _) = self.characteristic(source, u, v);
            let du = (self.characteristic(source, u + ku, v).0 - self.characteristic(source, u - ku, v).0) / (2.0 * ku);
            let dv = (self.characteristic(source, u, v + kv).0 - self.characteristic(source, u, v - kv).0) / (2.0 * kv);
            let lu = (self.source_reduced(source, u + ku, v).0 - self.source_reduced(source, u - ku, v).0) / (2.0 * ku);
            let lv = (self.source_reduced(source, u, v + kv).0 - self.source_reduced(source, u, v - kv).0) / (2.0 * kv);
            let norm = (lu.hypot(lv) * du.hypot(dv)).max(1e-300);
            [dd, (lu * dv - lv * du) / norm]
        };
        for (k, &(i, j, u0, v0, level)) in crossings.iter().enumerate() {
            let mut is_min = true;
            let mut is_max = true;
            for di in [-1i64, 0, 1] {
                for dj in [-1i64, 0, 1] {
                    let i2 = i as i64 + di;
                    let j2 = if v_periodic { (j as i64 + dj).rem_euclid(nv as i64) } else { j as i64 + dj };
                    if i2 < 0 || j2 < 0 {
                        continue;
                    }
                    if let Some(list) = buckets.get(&(i2 as usize, j2 as usize)) {
                        for &m in list {
                            if m == k {
                                continue;
                            }
                            if crossings[m].4 < level {
                                is_min = false;
                            }
                            if crossings[m].4 > level {
                                is_max = false;
                            }
                        }
                    }
                }
            }
            if !(is_min || is_max) {
                continue;
            }
            let (mut u, mut v) = (u0, v0);
            let mut converged = false;
            for _ in 0..40 {
                let f = fold(u, v);
                let (su, sv) = (ku * 10.0, kv * 10.0);
                let fu1 = fold(u + su, v);
                let fu0 = fold(u - su, v);
                let fv1 = fold(u, v + sv);
                let fv0 = fold(u, v - sv);
                let j00 = (fu1[0] - fu0[0]) / (2.0 * su);
                let j01 = (fv1[0] - fv0[0]) / (2.0 * sv);
                let j10 = (fu1[1] - fu0[1]) / (2.0 * su);
                let j11 = (fv1[1] - fv0[1]) / (2.0 * sv);
                let det = j00 * j11 - j01 * j10;
                if !det.is_finite() || det.abs() < 1e-300 {
                    break;
                }
                let du = -(f[0] * j11 - f[1] * j01) / det;
                let dv = -(j00 * f[1] - j10 * f[0]) / det;
                // Stay near the seed: a fold is local to its crossing.
                let cap = 4.0 * ((ur[1] - ur[0]) / (nu as f64)).max((vr[1] - vr[0]) / (nv as f64));
                let scale = (du.hypot(dv) / cap).max(1.0);
                u += du / scale;
                v += dv / scale;
                if du.hypot(dv) < 1e-12 * (ur[1] - ur[0]).max(vr[1] - vr[0]) {
                    converged = true;
                    break;
                }
            }
            let f = fold(u, v);
            if !(converged || (f[0].abs() < 1e-9 && f[1].abs() < 1e-5)) {
                continue;
            }
            if u_periodic {
                u = ur[0] + (u - ur[0]).rem_euclid(ur[1] - ur[0]);
            }
            if v_periodic {
                v = vr[0] + (v - vr[0]).rem_euclid(vr[1] - vr[0]);
            }
            if u > ur[0] && u < ur[1] && (v_periodic || (v > vr[0] && v < vr[1])) {
                out.push(self.source_reduced(source, u, v));
                params.push((u, v));
            }
        }
        // Kinks: roots of D along each non-periodic side of the face.
        let mut sides: Vec<(bool, f64)> = Vec::new(); // (along v at fixed u, the fixed value)
        if !u_periodic {
            sides.push((true, ur[0]));
            sides.push((true, ur[1]));
        }
        if !v_periodic {
            sides.push((false, vr[0]));
            sides.push((false, vr[1]));
        }
        for (along_v, fixed) in sides {
            let (range, n) = if along_v { (vr, nv * 4) } else { (ur, nu * 4) };
            let at = |t: f64| if along_v { (fixed, t) } else { (t, fixed) };
            let value = |t: f64| {
                let (u, v) = at(t);
                self.characteristic(source, u, v).0
            };
            let mut previous = value(range[0]);
            for k in 1..=n {
                let t = range[0] + (range[1] - range[0]) * k as f64 / n as f64;
                let current = value(t);
                if previous * current < 0.0 {
                    let (mut a, mut b) = (t - (range[1] - range[0]) / n as f64, t);
                    let fa = previous;
                    for _ in 0..100 {
                        let m = 0.5 * (a + b);
                        if (value(m) < 0.0) == (fa < 0.0) {
                            a = m;
                        } else {
                            b = m;
                        }
                    }
                    let (u, v) = at(0.5 * (a + b));
                    out.push(self.source_reduced(source, u, v));
                    params.push((u, v));
                }
                previous = current;
            }
        }
    }

    fn source_critical(&self, index: usize) -> (Vec<(f64, f64)>, Vec<(f64, f64)>, Vec<Option<[f64; 2]>>) {
        let source = self.sources[index];
        let mut out = Vec::new();
        let mut params = Vec::new();
        let mut bands = Vec::new();
        if Self::is_face(source) {
            let grid = self.grids[index].as_ref().expect("face grid");
            let (ur, vr, periodic) = self.domain(source);
            let at = |i: usize, j: usize| grid.values[i * grid.nv + j].0;
            let u_periodic = self.u_periodic(source);
            // A periodic first parameter has its last row equal to its first.
            let rows = if u_periodic { grid.nu - 1 } else { grid.nu };
            for i in 0..rows {
                if !u_periodic && (i == 0 || i + 1 == grid.nu) {
                    continue;
                }
                for j in 0..grid.nv {
                    if !periodic && (j == 0 || j + 1 == grid.nv) {
                        continue;
                    }
                    let here = at(i, j);
                    let mut is_min = true;
                    let mut is_max = true;
                    for di in [-1i64, 0, 1] {
                        for dj in [-1i64, 0, 1] {
                            if di == 0 && dj == 0 {
                                continue;
                            }
                            let i2 = ((i as i64 + di).rem_euclid(rows as i64)) as usize;
                            let j2 = ((j as i64 + dj).rem_euclid(grid.nv as i64)) as usize;
                            let there = at(i2, j2);
                            if there < here {
                                is_min = false;
                            }
                            if there > here {
                                is_max = false;
                            }
                        }
                    }
                    if !(is_min || is_max) {
                        continue;
                    }
                    // Newton on ∇ℓ = 0.
                    let (mut u, mut v) = Self::grid_param(grid, i, j);
                    let hu = 1e-5 * (ur[1] - ur[0]);
                    let hv = 1e-5 * (vr[1] - vr[0]);
                    let level = |u: f64, v: f64| self.source_reduced(source, u, v).0;
                    for _ in 0..50 {
                        let f = level(u, v);
                        let fu = (level(u + hu, v) - level(u - hu, v)) / (2.0 * hu);
                        let fv = (level(u, v + hv) - level(u, v - hv)) / (2.0 * hv);
                        let fuu = (level(u + hu, v) - 2.0 * f + level(u - hu, v)) / (hu * hu);
                        let fvv = (level(u, v + hv) - 2.0 * f + level(u, v - hv)) / (hv * hv);
                        let fuv = (level(u + hu, v + hv) - level(u + hu, v - hv) - level(u - hu, v + hv)
                            + level(u - hu, v - hv))
                            / (4.0 * hu * hv);
                        let det = fuu * fvv - fuv * fuv;
                        if det.abs() < 1e-300 {
                            break;
                        }
                        let du = -(fu * fvv - fv * fuv) / det;
                        let dv = -(fuu * fv - fuv * fu) / det;
                        u += du;
                        v += dv;
                        if du.abs() < 1e-14 && dv.abs() < 1e-14 {
                            break;
                        }
                    }
                    if u_periodic {
                        u = ur[0] + (u - ur[0]).rem_euclid(ur[1] - ur[0]);
                    }
                    if periodic {
                        v = vr[0] + (v - vr[0]).rem_euclid(vr[1] - vr[0]);
                    }
                    if u >= ur[0] && u <= ur[1] && (periodic || (v >= vr[0] && v <= vr[1])) {
                        let tip = self.source_reduced(source, u, v);
                        // The grid's levels about the node the search began at
                        // and about the node nearest where it ended, with the tip's.
                        let nearest = {
                            let fi = ((u - ur[0]) / (ur[1] - ur[0]) * (grid.nu - 1) as f64).round();
                            let span = if periodic { grid.nv } else { grid.nv - 1 };
                            let fj = ((v - vr[0]) / (vr[1] - vr[0]) * span as f64).round();
                            ((fi.max(0.0) as usize).min(grid.nu - 1), (fj.max(0.0) as usize).min(grid.nv - 1))
                        };
                        let (mut low, mut high) = (tip.0, tip.0);
                        for (ci, cj) in [(i, j), nearest] {
                            for di in [-1i64, 0, 1] {
                                for dj in [-1i64, 0, 1] {
                                    let i2 = if u_periodic { (ci as i64 + di).rem_euclid(rows as i64) } else { (ci as i64 + di).clamp(0, grid.nu as i64 - 1) } as usize;
                                    let j2 = if periodic { (cj as i64 + dj).rem_euclid(grid.nv as i64) } else { (cj as i64 + dj).clamp(0, grid.nv as i64 - 1) } as usize;
                                    let level = at(i2, j2);
                                    low = low.min(level);
                                    high = high.max(level);
                                }
                            }
                        }
                        out.push(tip);
                        params.push((u, v));
                        bands.push(Some([low, high]));
                    }
                }
            }
            self.folds_and_kinks(source, grid, &mut out, &mut params);
            bands.resize(params.len(), None);
        } else {
            let (range, _, _) = self.domain(source);
            let n = 2048;
            let param = |k: usize| range[0] + (range[1] - range[0]) * k as f64 / n as f64;
            let values: Vec<f64> = (0..=n).map(|k| self.source_reduced(source, param(k), 0.0).0).collect();
            // A closed edge (a circle) has no ends: its seam sample is read
            // between its neighbours across the seam like any other.
            let periodic = edge_tips_on() && self.edge_periodic(source);
            let first = if periodic { 0 } else { 1 };
            for k in first..n {
                let (a, b, c) = if k == 0 { (values[n - 1], values[0], values[1]) } else { (values[k - 1], values[k], values[k + 1]) };
                if (b <= a && b <= c) || (b >= a && b >= c) {
                    let sign = if b <= a && b <= c { 1.0 } else { -1.0 };
                    let before = if k == 0 { range[0] - (range[1] - range[0]) / n as f64 } else { param(k - 1) };
                    let (mut lo, mut hi) = (before, param(k + 1));
                    let ratio = 0.618_033_988_749_894_9;
                    for _ in 0..100 {
                        let c1 = hi - ratio * (hi - lo);
                        let d1 = lo + ratio * (hi - lo);
                        if sign * self.source_reduced(source, c1, 0.0).0 < sign * self.source_reduced(source, d1, 0.0).0 {
                            hi = d1;
                        } else {
                            lo = c1;
                        }
                    }
                    let mut at = 0.5 * (lo + hi);
                    if periodic {
                        at = range[0] + (at - range[0]).rem_euclid(range[1] - range[0]);
                    }
                    out.push(self.source_reduced(source, at, 0.0));
                    params.push((at, 0.0));
                }
            }
        }
        (out, params, bands)
    }
}

/// Are two sources the same boundary piece of the sweep: the same source, or
/// a piece and the one that continues it across a set-periodic motion's wrap?
/// A face handing over to the edge that bounds it is NOT the same: the V
/// wheel's flank meets its tip circle's image at a kink, and fitting one curve
/// through it read the groove 1.5e-6 off (split: 1.1e-8).
fn same_or_bounding(engine: &Engine, a: usize, b: usize) -> bool {
    if a == b {
        return true;
    }
    let pieces = match (&engine.bar, engine.tool) {
        (Some(bar), _) => bar.piece_count(),
        (None, SweptTool::Revolved { meridian, .. }) => meridian.len(),
        (None, SweptTool::Prism { outline, .. }) => outline.len(),
        (None, SweptTool::Bar { section, .. }) => section.len(),
    };
    // (piece of the face, piece whose start the edge is)
    let face = |s: Source| match s {
        Source::RevolvedFace { piece } | Source::PrismFace { piece } | Source::ScrewPrismSide { piece } | Source::BarSide { piece } => Some(piece),
        _ => None,
    };
    let edge = |s: Source| match s {
        Source::RevolvedCorner { piece } | Source::PrismVertex { piece } | Source::ScrewPrismEdge { piece } | Source::BarEdge { piece } => Some(piece),
        _ => None,
    };
    let (sa, sb) = (engine.sources[a], engine.sources[b]);
    // Across the wrap, piece `k` continues as `wrap[k]`.
    let same_piece = |x: usize, y: usize| {
        x == y || engine.wrap.as_ref().is_some_and(|map| map[x] == y || map[y] == x)
    };
    let bounds = |f: usize, e: usize| {
        same_piece(e, f) || same_piece(e, (f + 1) % pieces)
    };
    let _ = bounds;
    match (face(sa), edge(sa), face(sb), edge(sb)) {
        (Some(f), _, Some(g), _) => same_piece(f, g),
        (_, Some(e), _, Some(g)) => same_piece(e, g),
        _ => false,
    }
}

/// Do two interval lists describe the same structure (same count, each end on
/// the same source or one that hands over to it smoothly, matched in order)?
fn compatible(engine: &Engine, a: &[Interval], b: &[Interval]) -> bool {
    let angular = engine.angular;
    if a.len() != b.len() {
        return false;
    }
    // Match each interval of `a` to the one of `b` nearest its middle.
    let mut used = vec![false; b.len()];
    for x in a {
        let mid = 0.5 * (x.lo + x.hi);
        let mut best = None;
        let mut best_distance = f64::INFINITY;
        for (k, y) in b.iter().enumerate() {
            let other = 0.5 * (y.lo + y.hi);
            let d = if angular { wrap_pi(mid - other).abs() } else { (mid - other).abs() };
            if d < best_distance {
                best_distance = d;
                best = Some(k);
            }
        }
        let Some(k) = best else { return false };
        let y = &b[k];
        let overlap = if angular {
            let shift = (wrap_pi(y.lo - x.lo)) - (y.lo - x.lo);
            let (ylo, yhi) = (y.lo + shift, y.hi + shift);
            x.hi.min(yhi) - x.lo.max(ylo)
        } else {
            x.hi.min(y.hi) - x.lo.max(y.lo)
        };
        if used[k]
            || overlap < 0.0
            || !same_or_bounding(engine, x.lo_source, y.lo_source)
            || !same_or_bounding(engine, x.hi_source, y.hi_source)
        {
            return false;
        }
        used[k] = true;
    }
    true
}

/// A boundary piece in reduced coordinates, as a polyline of exact samples
/// (the first and last are the piece's ends) with their `σ`.
struct Piece {
    points: Vec<(f64, f64)>,
    sigma: Vec<f64>,
    /// A straight level segment (built exactly, not fitted).
    level_segment: bool,
}

/// Build the sweep of `tool` along `motion` inside `clip`, as one body per
/// connected region of the reduced section.
pub fn sweep_solid_within(
    tool: &SweptTool,
    motion: &SolidMotion,
    clip: &SweepClip,
) -> Result<Vec<BrepSolid>, KernelRefusal> {
    sweep_solid_within_routes(tool, motion, clip, true)
}

/// [`sweep_solid_within`]'s routes, the turned shadow tried when `shadow`.
fn sweep_solid_within_routes(
    tool: &SweptTool,
    motion: &SolidMotion,
    clip: &SweepClip,
    shadow: bool,
) -> Result<Vec<BrepSolid>, KernelRefusal> {
    // A convex polygon's prism carried round a closed planar motion (turns
    // about axes along its own, ending where it starts: a planet on its
    // carrier): the plane region its section covers, found exactly and
    // extruded. It is the whole sweep, so it holds whatever lies in the clip.
    if let SweptTool::Prism { origin, normal, x_axis, outline, from, to } = tool {
        if motion.steps.len() >= 2 {
            let steps: Vec<(Vec3, Vec3, f64, f64)> = motion.steps.iter().map(|step| (step.axis_origin, step.axis_direction, step.turn, step.advance)).collect();
            if let Some(body) = crate::solid_sweep_caps::closed_planar_prism(*origin, *normal, *x_axis, outline, *from, *to, &steps, motion.from, motion.to)? {
                return Ok(vec![body]);
            }
        }
    }
    // A solid of revolution turned about an axis crossing its own at right
    // angles, its ends clear of the clip's wedge: its exact turned shadow
    // (`solid_sweep_turn_shadow`, `BREP_SWEEP_REVOLVED_TURN_SHADOW`, default on).
    {
        use crate::solid_sweep_turn_shadow as shadow;
        let (on, check) = (shadow::revolved_turn_shadow_on(), shadow::revolved_turn_shadow_check_on());
        if shadow && (on || check) {
            if let Some(body) = shadow::revolved_turn_shadow(tool, motion, clip)? {
                if !check {
                    return Ok(vec![body]);
                }
                let shadow_body = body;
                let parts = sweep_solid_within_routes(tool, motion, clip, false)?;
                let within = |b: &BrepSolid| crate::solid_mass_properties(&clip_region(b, clip)?).ok().map(|m| m.volume);
                shadow::record_check(&shadow_body, &parts, within);
                return Ok(parts);
            }
        }
    }
    // A disc's prism turned partway about an axis along it, held whole by the
    // clip: its region of arcs, exactly, extruded (`turned_disc`,
    // `BREP_SWEEP_TURNED_DISC`, default on); None leaves it to the routes below.
    if let Some(parts) = crate::turned_disc::turned_disc(tool, motion, clip)? {
        return Ok(parts);
    }
    // A straight-sided prism turned about axes along it: its exact planar
    // region, extruded (default off).
    if crate::planar_region::planar_region_on() {
        if let Some(bodies) = crate::planar_region::sweep_prism_planar_region(tool, motion, clip)? {
            return Ok(bodies);
        }
    }
    // A prism standing along the clip's axis, turned partway about it, one end of the turn clear
    // of the clip's angle window: the band it passes over and its pose at the other end, exactly
    // (`turn_window`, `BREP_SWEEP_TURN_WINDOW`, default on); None leaves it to the engine below.
    if crate::turn_window::turn_window_on() {
        if let Some(parts) = crate::turn_window::turn_window(tool, motion, clip)? {
            return Ok(parts);
        }
    }
    // A convex prism with arcs in its outline slid in its own plane: its whole sweep, exactly
    // (`slide_prism`, `BREP_SWEEP_SLIDE_PRISM`, on unless =0); None leaves it to the engine below.
    if crate::slide_prism::slide_prism_on() {
        if let Some(parts) = crate::slide_prism::slide_prism(tool, motion, clip)? {
            return Ok(parts);
        }
    }
    level_sweep(tool, motion, clip, false).map(|bodies| bodies.unwrap_or_default())
}

/// The clip region less the sweep of `tool` along `motion` (default on;
/// `BREP_SWEEP_CLIP_LESS=0` answers None, so the caller subtracts the sweep): the workpiece the clip names (a rod: radius
/// from 0, no angle window) with everything the tool passes through taken
/// out, built by the level engine directly, without a boolean. At each level
/// the material is what the sweep leaves; its walls are the sweep's own, and
/// at the clip's outer radius the boundary is the circle less the sweep's
/// spans there. Over a crest (`BREP_SWEEP_CLIP_LESS_CREST`, on unless =0) it is
/// what stays below the crest. `None` where this is not built (another class than a screw,
/// a crest with that switch off, a sweep that never reaches the outer radius or leaves more than
/// one region, or anything the level engine refuses): the caller subtracts
/// the sweep instead, and that route answers for its own refusals.
pub fn sweep_clip_less(tool: &SweptTool, motion: &SolidMotion, clip: &SweepClip) -> Result<Option<Vec<BrepSolid>>, KernelRefusal> {
    if !clip_less_on() || clip.radius[0] != 0.0 || clip.angle.is_some() {
        return Ok(None);
    }
    Ok(level_sweep(tool, motion, clip, true).unwrap_or(None))
}

/// The switch for [`sweep_clip_less`] (default on).
pub fn clip_less_on() -> bool {
    crate::switch!("BREP_SWEEP_CLIP_LESS", true)
}

/// Whether a closed loop of curves is shown simple: no two of its pieces meet
/// but consecutive ones at their shared end. Each span of a spline lies in the
/// hull of its control points, so within `d` of its chord, `d` the farthest of
/// them from it; two spans whose chords stand further apart than their two `d`
/// cannot meet. Spans next to each other (in one curve, or the end spans of
/// consecutive curves at their shared point) are compared instead by the cones
/// their points span from the shared point, in the section's plane (`normal`):
/// cones apart but for it, the pieces meet only there. Each curve is read as
/// its Bézier pieces, whose points lie close about it and rise along its chord
/// (so it does not cross itself). `false` where
/// this does not show it, though the loop may yet be simple.
pub(crate) fn section_is_simple(profile: &[NurbsCurve], normal: Vec3, scale: f64) -> bool {
    struct Span {
        curve: usize,
        index: usize,
        last: bool,
        a: Vec3,
        b: Vec3,
        reach: f64,
        lo: Vec3,
        hi: Vec3,
        hull: Vec<Vec3>,
    }
    let point = |p: &crate::Vec4| -> Option<Vec3> { (p.w > 0.0).then(|| Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w)) };
    let mut spans = Vec::new();
    for (curve, c) in profile.iter().enumerate() {
        // Its Bézier pieces: each lies in the hull of its own points, and ends on them.
        let zero = crate::Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
        let blend = |a: crate::Vec4, b: crate::Vec4, alpha: f64| a.scale(alpha).add(b.scale(1.0 - alpha));
        let Some(pieces) = crate::curve::bezier_decompose_raw(&c.knots, &c.control_points, c.degree, zero, blend) else { return false };
        // A piece far from its chord (a wide arc) is halved, by de Casteljau, until it lies close.
        let mut close: Vec<(Vec<Vec3>, Vec3, Vec3, f64)> = Vec::new();
        let mut stack: Vec<(Vec<crate::Vec4>, usize)> = pieces.into_iter().rev().map(|piece| (piece, 0)).collect();
        while let Some((piece, depth)) = stack.pop() {
            let Some(hull) = piece.iter().map(point).collect::<Option<Vec<_>>>() else { return false };
            let (a, b) = (hull[0], hull[hull.len() - 1]);
            let reach = hull.iter().map(|&q| segment_distance(q, q, a, b)).fold(0.0, f64::max);
            // Its points rising strictly along the chord, the piece is a graph over it
            // (variation diminishing, weights positive): it cannot cross itself.
            let chord = b.sub(a);
            let rising = hull.windows(2).all(|w| w[1].sub(w[0]).dot(chord) > 0.0);
            if (reach > 0.05 * chord.length() || !rising) && depth < 8 {
                let (mut left, mut right, mut row) = (Vec::new(), Vec::new(), piece);
                while !row.is_empty() {
                    left.push(row[0]);
                    right.push(row[row.len() - 1]);
                    row = row.windows(2).map(|w| blend(w[0], w[1], 0.5)).collect();
                }
                right.reverse();
                stack.push((right, depth + 1));
                stack.push((left, depth + 1));
                continue;
            }
            if !rising {
                return false;
            }
            close.push((hull, a, b, reach));
        }
        let total = close.len();
        for (index, (hull, a, b, reach)) in close.into_iter().enumerate() {
            let lo = hull.iter().fold(Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY), |m, q| Vec3::new(m.x.min(q.x), m.y.min(q.y), m.z.min(q.z)));
            let hi = hull.iter().fold(Vec3::new(f64::NEG_INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY), |m, q| Vec3::new(m.x.max(q.x), m.y.max(q.y), m.z.max(q.z)));
            spans.push(Span { curve, index, last: index + 1 == total, a, b, reach, lo, hi, hull });
        }
    }
    let count = profile.len();
    let margin = 1e-12 * scale;
    // Directions in the section's plane, for neighbours' cones.
    let Ok(n) = normal.normalized() else { return false };
    let Ok(e1) = (if n.x.abs() < 0.9 { n.cross(Vec3::new(1.0, 0.0, 0.0)) } else { n.cross(Vec3::new(0.0, 1.0, 0.0)) }).normalized() else { return false };
    let e2 = n.cross(e1);
    let origin = spans.first().map(|s| s.a).unwrap_or(Vec3::new(0.0, 0.0, 0.0));
    // The arc of directions from `q` its points span (start, width), or None if
    // it is not shown narrower than a half turn or a point stands off the plane.
    let cone = |hull: &[Vec3], q: Vec3| -> Option<(f64, f64)> {
        let mut angles = Vec::new();
        for p in hull {
            let d = p.sub(q);
            if d.dot(n).abs() > 1e-9 * scale {
                return None;
            }
            if d.length() > 1e-12 * scale {
                angles.push(d.dot(e2).atan2(d.dot(e1)));
            }
        }
        let first = *angles.first()?;
        let wrap = |x: f64| (x - first + PI).rem_euclid(TAU) - PI;
        let (lo, hi) = angles.iter().fold((0.0f64, 0.0f64), |(lo, hi), &x| (lo.min(wrap(x)), hi.max(wrap(x))));
        (hi - lo < PI - 1e-9).then_some((first + lo, hi - lo))
    };
    let within = |x: f64, start: f64, width: f64| (x - start).rem_euclid(TAU) <= width + 1e-12;
    for (k, s) in spans.iter().enumerate() {
        for t in &spans[k + 1..] {
            let neighbours = if s.curve == t.curve {
                t.index == s.index + 1 || (count == 1 && s.index == 0 && t.last)
            } else {
                let next = |x: &Span, y: &Span| (x.curve + 1) % count == y.curve && x.last && y.index == 0;
                next(s, t) || next(t, s)
            };
            if neighbours {
                // Each lies in the cone its points span from the shared end; the
                // cones apart but for that point, the pieces meet only there.
                let q = if s.b.sub(t.a).length() <= s.a.sub(t.b).length() { s.b } else { s.a };
                let (Some((a0, wa)), Some((b0, wb))) = (cone(&s.hull, q), cone(&t.hull, q)) else { return false };
                if within(a0, b0, wb) || within(a0 + wa, b0, wb) || within(b0, a0, wa) || within(b0 + wb, a0, wa) {
                    return false;
                }
                continue;
            }
            // The hulls' boxes apart: they cannot meet.
            if s.hi.x < t.lo.x || t.hi.x < s.lo.x || s.hi.y < t.lo.y || t.hi.y < s.lo.y || s.hi.z < t.lo.z || t.hi.z < s.lo.z {
                continue;
            }
            let flat = |p: Vec3| [p.sub(origin).dot(e1), p.sub(origin).dot(e2)];
            if planar_segment_gap(flat(s.a), flat(s.b), flat(t.a), flat(t.b)) <= s.reach + t.reach + margin {
                return false;
            }
        }
    }
    true
}

/// The least distance between the segments `a0 a1` and `b0 b1` of a plane,
/// zero wherever they may cross or touch: the orientation tests decide that,
/// a sign within roundoff of zero counted as touching; apart, the least
/// distance is from an end of one to the other, which nothing cancels in.
fn planar_segment_gap(a0: [f64; 2], a1: [f64; 2], b0: [f64; 2], b1: [f64; 2]) -> f64 {
    let sub = |p: [f64; 2], q: [f64; 2]| [p[0] - q[0], p[1] - q[1]];
    let cross = |u: [f64; 2], v: [f64; 2]| u[0] * v[1] - u[1] * v[0];
    let norm = |u: [f64; 2]| u[0].hypot(u[1]);
    // The sign of the turn p q r, None within roundoff of zero.
    let side = |p: [f64; 2], q: [f64; 2], r: [f64; 2]| -> Option<bool> {
        let (u, v) = (sub(q, p), sub(r, p));
        let turn = cross(u, v);
        (turn.abs() > 1e-12 * norm(u) * norm(v)).then_some(turn > 0.0)
    };
    let straddles = |p: Option<bool>, q: Option<bool>| p.is_none() || q.is_none() || p != q;
    let (o1, o2, o3, o4) = (side(a0, a1, b0), side(a0, a1, b1), side(b0, b1, a0), side(b0, b1, a1));
    let collinear = o1.is_none() && o2.is_none() && o3.is_none() && o4.is_none();
    if !collinear && straddles(o1, o2) && straddles(o3, o4) {
        return 0.0;
    }
    let to_segment = |p: [f64; 2], q0: [f64; 2], q1: [f64; 2]| -> f64 {
        let (d, w) = (sub(q1, q0), sub(p, q0));
        let length = d[0] * d[0] + d[1] * d[1];
        let t = if length > 0.0 { ((w[0] * d[0] + w[1] * d[1]) / length).clamp(0.0, 1.0) } else { 0.0 };
        norm([w[0] - d[0] * t, w[1] - d[1] * t])
    };
    to_segment(a0, b0, b1).min(to_segment(a1, b0, b1)).min(to_segment(b0, a0, a1)).min(to_segment(b1, a0, a1))
}

/// The least distance between the segments `a0 a1` and `b0 b1`.
fn segment_distance(a0: Vec3, a1: Vec3, b0: Vec3, b1: Vec3) -> f64 {
    let (u, v, w) = (a1.sub(a0), b1.sub(b0), a0.sub(b0));
    let (a, b, c, d, e) = (u.dot(u), u.dot(v), v.dot(v), u.dot(w), v.dot(w));
    let denominator = a * c - b * b;
    let clamp = |x: f64| x.clamp(0.0, 1.0);
    let (mut s, mut t);
    if a <= f64::MIN_POSITIVE && c <= f64::MIN_POSITIVE {
        return w.length();
    } else if a <= f64::MIN_POSITIVE {
        s = 0.0;
        t = clamp(e / c);
    } else if c <= f64::MIN_POSITIVE {
        t = 0.0;
        s = clamp(-d / a);
    } else {
        s = if denominator > 1e-300 { clamp((b * e - c * d) / denominator) } else { 0.0 };
        t = (b * s + e) / c;
        if t < 0.0 {
            t = 0.0;
            s = clamp(-d / a);
        } else if t > 1.0 {
            t = 1.0;
            s = clamp((b - d) / a);
        }
    }
    a0.add(u.scale(s)).sub(b0.add(v.scale(t))).length()
}

/// The switch for the screw route's loft without its self-intersection scan
/// where the walls are carried (default on; `=0` scans as before).
fn screw_loft_unscanned_on() -> bool {
    crate::switch!("BREP_SWEEP_SCREW_LOFT_UNSCANNED", true)
}

/// The switch for [`sweep_clip_less`] over a screw whose turns meet at a crest
/// (default on; `=0` answers None): above the crest the sweep takes all the clip holds, so the
/// clip less the sweep is what stays below it, which the engine builds anyway.
pub fn clip_less_crest_on() -> bool {
    crate::switch!("BREP_SWEEP_CLIP_LESS_CREST", true)
}

/// The level engine: the sweep within the clip, or (`complement`) the clip
/// less the sweep, `None` where the complement is not built.
fn level_sweep(tool: &SweptTool, motion: &SolidMotion, clip: &SweepClip, complement: bool) -> Result<Option<Vec<BrepSolid>>, KernelRefusal> {
    let narrowed: SweepClip;
    // --- Frame and classification.
    let ez = clip
        .axis_direction
        .normalized()
        .or_refuse(KernelStage::Collect, "clip_axis")?;
    let ex = clip
        .reference
        .sub(ez.scale(clip.reference.dot(ez)))
        .normalized()
        .or_refuse(KernelStage::Collect, "clip_reference")?;
    let frame = Frame { origin: clip.axis_origin, ex, ey: ez.cross(ex), ez };
    if !(motion.from.is_finite() && motion.to.is_finite() && motion.to > motion.from) {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "motion_range",
            format!("{SOLID_SWEEP_REFUSAL}: the motion's range must run forwards"),
        ));
    }
    if motion.steps.is_empty() {
        return Err(KernelRefusal::input(KernelStage::Collect, "motion_empty", format!("{SOLID_SWEEP_REFUSAL}: no motion")));
    }
    let mut axes = Vec::with_capacity(motion.steps.len());
    for step in &motion.steps {
        axes.push(step.axis_direction.normalized().or_refuse(KernelStage::Collect, "step_axis")?);
    }
    if !(clip.radius[0] >= 0.0 && clip.radius[1] > clip.radius[0] && clip.axial[1] > clip.axial[0]) {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "clip_range",
            format!("{SOLID_SWEEP_REFUSAL}: the clip's ranges must be increasing"),
        ));
    }
    let on_axis = |origin: Vec3, axis: Vec3| -> bool {
        let parallel = axis.cross(ez).length() < 1e-12;
        let offset = origin.sub(clip.axis_origin);
        parallel && offset.sub(ez.scale(offset.dot(ez))).length() < 1e-9 * (1.0 + clip.radius[1])
    };
    // One screw about the clip's axis, as its axial advance per radian about +ez.
    let screw_about_clip = || -> Option<f64> {
        let step = motion.steps.first()?;
        (motion.steps.len() == 1 && step.turn != 0.0 && step.advance != 0.0 && on_axis(step.axis_origin, axes[0])).then(|| {
            let sense = axes[0].dot(ez).signum();
            (step.advance * sense) / (step.turn * sense)
        })
    };
    let mut bar: Option<crate::solid_sweep_bar::Bar> = None;
    let class = 'class: { match tool {
        SweptTool::Bar { origin, normal, section, from, to, draft } => {
            let Some(c) = screw_about_clip() else {
                return Err(refuse("motion_class", "a bar is swept here only by one screw about the clip's axis".into()));
            };
            bar = Some(crate::solid_sweep_bar::Bar::new(*origin, *normal, section, *from, *to, *draft)?);
            Class::Screw(c)
        }
        SweptTool::Revolved { meridian, .. } => {
            validate_outline(meridian, "meridian")?;
            if motion.steps.len() != 1 || !on_axis(motion.steps[0].axis_origin, axes[0]) {
                return Err(refuse(
                    "motion_class",
                    "a solid of revolution is swept here only by one screw or turn about the clip's axis".into(),
                ));
            }
            let step = motion.steps[0];
            let sense = axes[0].dot(ez).signum();
            if step.turn == 0.0 {
                return Err(refuse("motion_class", "a slide of a solid of revolution is not built here".into()));
            }
            if step.advance == 0.0 {
                Class::Turn
            } else {
                // axial advance per radian about +ez
                Class::Screw((step.advance * sense) / (step.turn * sense))
            }
        }
        SweptTool::Prism { normal, outline, from, to, origin, x_axis } => {
            validate_outline(outline, "prism")?;
            let n = normal.normalized().or_refuse(KernelStage::Collect, "prism_normal")?;
            let screw = motion.steps.len() == 1
                && motion.steps[0].turn != 0.0
                && motion.steps[0].advance != 0.0
                && on_axis(motion.steps[0].axis_origin, axes[0])
                && n.cross(ez).length() <= 1e-12;
            if screw {
                // A screw carries the prism's ends along, so the clip may run past them.
                let step = motion.steps[0];
                let sense = axes[0].dot(ez).signum();
                break 'class Class::Screw((step.advance * sense) / (step.turn * sense));
            }
            if n.cross(ez).length() > 1e-12 {
                // Across the screw's axis the prism is a bar with no draft.
                if let Some(c) = screw_about_clip() {
                    let xa = x_axis.sub(n.scale(x_axis.dot(n))).normalized().or_refuse(KernelStage::Collect, "prism_x_axis")?;
                    let ya = n.cross(xa);
                    let at = |q: [f64; 2]| origin.add(xa.scale(q[0])).add(ya.scale(q[1]));
                    let mut section = Vec::with_capacity(outline.len());
                    for piece in outline {
                        section.push(match *piece {
                            OutlinePiece::Line { from, to } => make_line(at(from), at(to)),
                            // an arc run clockwise is one run the other way about the mirrored axis
                            OutlinePiece::Arc { centre, radius, start, end } if end >= start => make_arc(at(centre), xa, ya, radius, start, end),
                            OutlinePiece::Arc { centre, radius, start, end } => make_arc(at(centre), xa, ya.scale(-1.0), radius, -start, -end),
                            OutlinePiece::Ellipse { .. } => {
                                return Err(refuse("prism_outline", "a prism across the screw's axis takes lines and circular arcs only".into()))
                            }
                        }
                        .or_refuse(KernelStage::Collect, "prism_outline")?);
                    }
                    bar = Some(crate::solid_sweep_bar::Bar::new(*origin, n, &section, *from, *to, 0.0)?);
                    break 'class Class::Screw(c);
                }
                return Err(refuse("motion_class", "a prism is swept here only along its own direction's clip axis".into()));
            }
            for (step, axis) in motion.steps.iter().zip(&axes) {
                let turn_ok = step.turn == 0.0 || axis.cross(n).length() < 1e-12;
                let advance_ok = step.advance == 0.0 || (step.turn == 0.0 && axis.dot(n).abs() < 1e-12);
                if !(turn_ok && advance_ok) {
                    return Err(refuse(
                        "motion_class",
                        "a prism is swept here only by turns about axes along it and slides across it".into(),
                    ));
                }
            }
            // The clip's axial range must lie within the prism's extent.
            let base = clip.axis_origin.sub(*origin).dot(n);
            let sense = ez.dot(n);
            let h0 = base + sense * clip.axial[0];
            let h1 = base + sense * clip.axial[1];
            if h0.min(h1) < *from || h0.max(h1) > *to {
                return Err(refuse(
                    "clip_past_prism",
                    "the clip reaches past the prism's ends, where the sweep is not a prism".into(),
                ));
            }
            Class::Planar
        }
    } };
    // A leaning end face folds into a wall of its own, which is not built.
    if let (Some(bar), Class::Screw(c)) = (&bar, class) {
        if bar.end_folds(clip.axis_origin, ez, c, clip.radius) {
            return Err(refuse(
                "bar_end_fold",
                "an end face of the bar leans to the screw's axis and folds inside the clip region, a wall this construction does not build".into(),
            ));
        }
    }
    let prism_height = match tool {
        SweptTool::Prism { from, to, .. } => 0.5 * (from + to),
        _ => 0.0,
    };

    // Does the motion end where it began, as a set? For a prism, every outline
    // vertex at the last position must sit on some vertex at the first (the plus
    // turns 540°, which its half-turn symmetry makes a whole period). The
    // permutation says which piece continues which across the wrap.
    let wrap: Option<Vec<usize>> = match tool {
        SweptTool::Bar { .. } => None,
        SweptTool::Prism { .. } if matches!(class, Class::Screw(_)) => None,
        SweptTool::Prism { origin, normal, x_axis, outline, .. } => {
            let probe = Engine {
                tool,
                motion,
                axes: axes.clone(),
                frame,
                class,
                clip,
                bar: None,
                crest_gap: false,
                sources: Vec::new(),
                grids: Vec::new(),
                critical: Vec::new(),
                critical_params: Vec::new(),
                critical_bands: Vec::new(),
                angular: true,
                prism_height,
                scale: 1.0,
                cache: std::cell::RefCell::new(std::collections::HashMap::new()),
                        edge_samples: std::cell::RefCell::new(std::collections::HashMap::new()),
                wrap: None,
                counters: std::cell::Cell::new((0, 0, 0, 0.0, 0.0)),
                jet: std::cell::Cell::new(extremum_jet_on() && !extremum_jet_check_on()),
                tool_frame: tool_frame(tool),
            };
            let n = normal.normalized_or(*normal);
            let xa = x_axis.normalized_or(*x_axis);
            let ya = n.cross(xa);
            let vertex = |k: usize, t: f64| {
                let q = outline[k].point(0.0);
                probe.motion_apply(t, origin.add(xa.scale(q[0])).add(ya.scale(q[1])).add(n.scale(prism_height)))
            };
            let size = scale_of(outline);
            let mut map = Vec::with_capacity(outline.len());
            for k in 0..outline.len() {
                let end = vertex(k, motion.to);
                match (0..outline.len()).find(|&j| vertex(j, motion.from).sub(end).length() < 1e-9 * size) {
                    Some(j) => map.push(j),
                    None => break,
                }
            }
            let consistent = map.len() == outline.len()
                && (0..outline.len()).all(|k| map[(k + 1) % outline.len()] == (map[k] + 1) % outline.len());
            consistent.then_some(map)
        }
        SweptTool::Revolved { .. } => None,
    };
    let periodic_motion = wrap.is_some();
    let mut sources = Vec::new();
    match tool {
        _ if bar.is_some() => {
            let bar = bar.as_ref().expect("bar");
            for piece in 0..bar.piece_count() {
                sources.push(Source::BarSide { piece });
                if !bar.periodic {
                    sources.push(Source::BarEdge { piece });
                }
                sources.push(Source::BarRim { piece, end: false });
                sources.push(Source::BarRim { piece, end: true });
            }
        }
        SweptTool::Bar { .. } => {}
        SweptTool::Revolved { meridian, .. } => {
            // A piece lying on the axis revolves into nothing, and a corner on the
            // axis into a point: neither bounds the tool.
            let on_axis = |p: [f64; 2]| p[0].abs() <= 1e-12 * scale_of(meridian);
            for piece in 0..meridian.len() {
                let lies_on_axis = matches!(meridian[piece], OutlinePiece::Line { from, to } if on_axis(from) && on_axis(to));
                if !lies_on_axis {
                    sources.push(Source::RevolvedFace { piece });
                }
                if !meridian[piece].is_full_circle() && !on_axis(meridian[piece].point(0.0)) {
                    sources.push(Source::RevolvedCorner { piece });
                }
            }
        }
        SweptTool::Prism { outline, .. } if matches!(class, Class::Screw(_)) => {
            for piece in 0..outline.len() {
                sources.push(Source::ScrewPrismSide { piece });
                if !outline[piece].is_full_circle() {
                    sources.push(Source::ScrewPrismEdge { piece });
                }
                sources.push(Source::ScrewPrismRim { piece, end: false });
                sources.push(Source::ScrewPrismRim { piece, end: true });
            }
        }
        SweptTool::Prism { outline, .. } => {
            for piece in 0..outline.len() {
                sources.push(Source::PrismFace { piece });
                if !outline[piece].is_full_circle() {
                    sources.push(Source::PrismVertex { piece });
                }
                if !periodic_motion {
                    sources.push(Source::PrismEnd { piece, end: false });
                    sources.push(Source::PrismEnd { piece, end: true });
                }
            }
        }
    }
    let scale = clip.radius[1].max(1.0);
    let mut engine = Engine {
        tool,
        motion,
        axes,
        frame,
        class,
        clip,
        bar,
        crest_gap: false,
        sources,
        grids: Vec::new(),
        critical: Vec::new(),
        critical_params: Vec::new(),
        critical_bands: Vec::new(),
        angular: class != Class::Turn,
        prism_height,
        scale,
        cache: std::cell::RefCell::new(std::collections::HashMap::new()),
        edge_samples: std::cell::RefCell::new(std::collections::HashMap::new()),
        wrap,
        counters: std::cell::Cell::new((0, 0, 0, 0.0, 0.0)),
        jet: std::cell::Cell::new(extremum_jet_on() && !extremum_jet_check_on()),
        tool_frame: tool_frame(tool),
    };
    engine.grids = engine
        .sources
        .iter()
        .map(|source| if Engine::is_face(*source) { Some(engine.build_grid(*source)) } else { None })
        .collect();
    let critical: Vec<_> = (0..engine.sources.len()).map(|k| engine.source_critical(k)).collect();
    engine.critical_params = critical.iter().map(|c| c.1.clone()).collect();
    engine.critical_bands = critical.iter().map(|c| c.2.clone()).collect();
    engine.critical = critical.into_iter().map(|c| c.0).collect();
    // The levels of the tool's points on its own axis (a cone's apex): the
    // envelope turns a corner there.
    let mut apex_levels: Vec<f64> = Vec::new();
    if let (SweptTool::Revolved { axis_origin, axis_direction, meridian, .. }, true) = (tool, apex_tip_on()) {
        let axis = axis_direction.normalized_or(*axis_direction);
        let count = meridian.len();
        for piece in 0..count {
            let corner = meridian[piece].point(0.0);
            if corner[0].abs() > 1e-12 * scale_of(meridian) {
                continue;
            }
            let apex = engine.reduce(engine.frame.local(axis_origin.add(axis.scale(corner[1]))));
            apex_levels.push(apex.0);
            // the faces on either side of the corner
            for neighbour in [piece, (piece + count - 1) % count] {
                if let Some(index) = engine.sources.iter().position(|source| matches!(source, Source::RevolvedFace { piece } if *piece == neighbour)) {
                    engine.critical[index].push(apex);
                }
            }
        }
    }

    // --- Ends: a screw or turn must not reach the clip at either end.
    //     A turn through a whole revolution or more is the exception: it
    //     carries the tool round onto itself, so its sweep is invariant
    //     under the turn wherever its ends lie.
    let whole_turn = class == Class::Turn
        && whole_turn_on()
        && (motion.steps[0].turn * (motion.to - motion.from)).abs() >= TAU * (1.0 - 1e-12);
    if matches!(class, Class::Screw(_) | Class::Turn) && !whole_turn {
        check_ends_clear(&engine)?;
    }

    // The clip less the sweep is built for a screw only.
    if complement && !matches!(class, Class::Screw(_)) {
        return Ok(None);
    }

    // --- A screw whose grooves meet: above a crest level nothing stays. Build
    //     what stays below it, and take that from the clip at the end.
    //     The clip less the sweep is then what stays itself (on unless =0).
    let mut crest = None;
    let mut kept_only = false;
    if matches!(class, Class::Screw(_)) && clip.radius[0] == 0.0 && clip.angle.is_none() && whole_level_on() {
        crest = crest_level(&engine)?;
        if complement && crest.is_some() {
            if !clip_less_crest_on() {
                return Ok(None);
            }
            kept_only = true;
        }
        if let Some(level) = crest {
            narrowed = SweepClip { radius: [0.0, level], ..clip.clone() };
            engine.clip = &narrowed;
            engine.crest_gap = true;
        }
    }
    // What stays below a crest is built as for the sweep; only the answer differs.
    let complement = complement && !kept_only;

    // --- A straight-sided prism along a screw's axis: its reduced section
    //     exactly (default off), built as the levels' pieces would be.
    if let (Class::Screw(c), None, None, true, SweptTool::Prism { origin, normal, x_axis, outline, from, to }) =
        (class, crest, engine.bar.as_ref(), crate::planar_region::screw_section_on() && !complement, tool)
    {
        let n = normal.normalized_or(*normal);
        let xa = x_axis.sub(n.scale(x_axis.dot(n))).normalized_or(*x_axis);
        let ya = n.cross(xa);
        let lines = outline.iter().all(|p| matches!(p, OutlinePiece::Line { .. }));
        if lines && clip.angle.is_none() {
            let corners: Vec<[f64; 2]> = outline
                .iter()
                .map(|p| {
                    let OutlinePiece::Line { from: q, .. } = p else { unreachable!() };
                    let l = engine.frame.local(origin.add(xa.scale(q[0])).add(ya.scale(q[1])));
                    [l[0], l[1]]
                })
                .collect();
            let (za, zb) = (engine.frame.local(origin.add(n.scale(*from)))[2], engine.frame.local(origin.add(n.scale(*to)))[2]);
            if let Some(loops) = crate::planar_region::screw_section_loops(corners, [za.min(zb), za.max(zb)], c, clip.radius)? {
                let mut bodies = Vec::with_capacity(loops.len());
                for arcs in loops {
                    let pieces: Vec<Piece> = arcs
                        .into_iter()
                        .map(|(points, level)| {
                            // (level, o): the reduced plane's polar coordinates, o unwrapped along the piece.
                            let mut out: Vec<(f64, f64)> = Vec::with_capacity(points.len());
                            for q in points {
                                let raw = q[1].atan2(q[0]);
                                let o = match out.last() {
                                    Some(&(_, previous)) => previous + wrap_pi(raw - previous),
                                    None => raw,
                                };
                                out.push((q[0].hypot(q[1]), o));
                            }
                            let m = out.len();
                            Piece { points: out, sigma: (0..m).map(|k| k as f64 / (m - 1) as f64).collect(), level_segment: level }
                        })
                        .collect();
                    bodies.push(build_body(&engine, &pieces)?);
                }
                return Ok(Some(bodies));
            }
        }
    }

    // --- Scan the levels for events.
    let (l0, l1) = (engine.clip.radius[0], engine.clip.radius[1]);
    let scan = 192;
    let mut levels: Vec<f64> = (0..=scan).map(|k| l0 + (l1 - l0) * k as f64 / scan as f64).collect();
    // Never sample exactly on a critical level: nudge the scan off them.
    for level in &mut levels {
        for critical in engine.critical.iter().flatten() {
            if (critical.0 - *level).abs() < 1e-9 * scale {
                *level += 1e-7 * (l1 - l0);
            }
        }
    }
    let mut structure = Vec::with_capacity(levels.len());
    for &level in &levels {
        structure.push(engine.intervals_at(level)?);
    }
    let debug = brep_geometry::env_read::var("BREP_DEBUG_SOLID_SWEEP").is_ok();
    let scan_events = |shortcut: bool| -> Result<Vec<f64>, KernelRefusal> {
        let mut breaks = vec![l0];
        for k in 0..scan {
            let (a, b) = (levels[k], levels[k + 1]);
            if shortcut && !compatible(&engine, &structure[k], &structure[k + 1]) {
                if let Some(c) = lone_critical_inside(&engine, a, b, scale) {
                    let step = CRITICAL_EVENT_STEP * scale;
                    let (below, above) = (c - step, c + step);
                    if below > a && above < b {
                        let (s_below, s_above) = (engine.intervals_at(below)?, engine.intervals_at(above)?);
                        // A birth or death: the count of intervals changes
                        // across the level (an interval merely sliding is
                        // incompatible too, but subdivision would smooth it
                        // away and name no event).
                        if s_below.len() != s_above.len() {
                            find_events(&engine, a, &structure[k], below, &s_below, &mut breaks, 0)?;
                            breaks.push(c);
                            critical_events_record(0, 0, 1);
                            find_events(&engine, above, &s_above, b, &structure[k + 1], &mut breaks, 0)?;
                            continue;
                        }
                    }
                }
            }
            find_events(&engine, a, &structure[k], b, &structure[k + 1], &mut breaks, 0)?;
        }
        breaks.push(l1);
        // Snap each event to a critical level of a source when one is that close.
        // A birth or death is found by bisection only to where the seeding first
        // sees the level's contour, which near a tip is a √ away from it: the
        // critical level is the exact one.
        let last = breaks.len() - 1;
        for level in breaks[1..last].iter_mut() {
            let mut nearest = *level;
            let mut distance = 1e-5 * scale;
            for critical in engine.critical.iter().flatten() {
                if (critical.0 - *level).abs() < distance {
                    distance = (critical.0 - *level).abs();
                    nearest = critical.0;
                }
            }
            *level = nearest;
        }
        Ok(breaks)
    };
    let mut breaks = if critical_events_check_on() {
        // The bisection's answer is kept; a shortcut that refuses where it
        // answered counts as a difference.
        let plain = scan_events(false)?;
        let short = scan_events(true);
        let same = match &short {
            Ok(short) => plain.len() == short.len() && plain.iter().zip(short).all(|(x, y)| (x - y).abs() <= 1e-12 * scale),
            Err(_) => false,
        };
        critical_events_record(1, u64::from(!same), 0);
        if !same && debug {
            eprintln!("critical events check: bisection {plain:?} against shortcut {:?}", short.as_ref().map_err(|e| e.to_string()));
        }
        plain
    } else {
        scan_events(critical_events_on())?
    };
    // An apex's level is a break even where no source hands over there: the
    // face's own contour turns a corner at the apex, and one band through it
    // could not be fitted (an upright cone turned in a window was refused).
    if apex_breaks_on() {
        for &level in &apex_levels {
            if level > l0 + 1e-9 * scale && level < l1 - 1e-9 * scale && !breaks.iter().any(|b| (b - level).abs() < 1e-9 * scale) {
                breaks.push(level);
            }
        }
    }
    breaks.sort_by(|a, b| a.total_cmp(b));
    // A source handing over to the next one at an edge can flicker over a few
    // bisection steps (the face's extremum sits a hair inside its domain); the
    // bands that leaves are far below any feature. Keep the first break of each
    // cluster, and the clip's own ends.
    let mut kept: Vec<f64> = Vec::with_capacity(breaks.len());
    for (index, &level) in breaks.iter().enumerate() {
        let is_end = index == 0 || index + 1 == breaks.len();
        match kept.last() {
            Some(&previous) if level - previous < 1e-5 * scale => {
                if is_end {
                    kept.pop();
                    kept.push(level);
                }
            }
            _ => kept.push(level),
        }
    }
    let mut breaks = kept;

    // --- Merges no critical point explains: a FOLD the face's own Newton cannot
    //     reach (the plus wheel's arm tip: its level varies by 1e-4 along the
    //     envelope there). The gap between the two merging ends closes as
    //     √(ℓf − ℓ), so gap² is smooth in ℓ: fit it as a quadratic through three
    //     levels below the event, outside the band where the extremum Newton
    //     flickers, and take its root as the merge level; the gap's middle,
    //     extrapolated the same way, is the merge point. Both ends' sources
    //     record it as a critical point, and the bands keep their samples away
    //     from it (`fold_ends`).
    let mut fold_ends: Vec<f64> = Vec::new();
    for index in 1..breaks.len().saturating_sub(1) {
        let level = breaks[index];
        let snapped = engine.critical.iter().flatten().any(|c| (c.0 - level).abs() < 1e-9 * scale);
        if snapped {
            continue;
        }
        let room = (level - breaks[index - 1]).min(breaks[index + 1] - level);
        // Close enough that the √ law holds to the fit's order, far enough to be
        // clear of the flicker (the plus wheel: 2e-4 out, flicker inside 1e-5).
        let delta = (5e-6 * scale).min(room / 8.0);
        let below = engine.intervals_at(level - delta)?;
        let above = engine.intervals_at(level + delta)?;
        if below.len() <= above.len() {
            continue;
        }
        // Adjacent intervals below whose facing ends close into one above.
        let mut refined: Vec<(f64, f64, usize, usize)> = Vec::new();
        for k in 0..below.len() {
            let (x, y) = (below[k], below[(k + 1) % below.len()]);
            if !engine.angular && k + 1 == below.len() {
                break;
            }
            let gap_at = |intervals: &[Interval]| -> Option<(f64, f64)> {
                // the pair nearest (x.hi, y.lo) at this level
                let mut best: Option<(f64, f64, f64)> = None;
                for i in 0..intervals.len() {
                    let (p, q) = (intervals[i], intervals[(i + 1) % intervals.len()]);
                    let d = engine.o_difference(p.hi, x.hi).abs() + engine.o_difference(q.lo, y.lo).abs();
                    if best.map_or(true, |b| d < b.2) {
                        let gap = engine.o_difference(q.lo, p.hi);
                        best = Some((gap, p.hi + 0.5 * gap, d));
                    }
                }
                best.map(|b| (b.0, b.1))
            };
            let mut samples = Vec::new();
            for factor in [1.0, 2.0, 4.0] {
                let l = level - delta * factor;
                let intervals = engine.intervals_at(l)?;
                if intervals.len() != below.len() {
                    break;
                }
                if let Some((gap, middle)) = gap_at(&intervals) {
                    samples.push((l, gap, middle));
                }
            }
            if samples.len() < 3 || samples.iter().any(|s| s.1 <= 0.0 || s.1 > 0.5) {
                continue;
            }
            // Quadratic through (l, gap²); its root above the samples.
            let quad = |values: [f64; 3]| -> (f64, f64, f64) {
                let (x0, x1, x2) = (samples[0].0, samples[1].0, samples[2].0);
                let (y0, y1, y2) = (values[0], values[1], values[2]);
                let d01 = (y0 - y1) / (x0 - x1);
                let d12 = (y1 - y2) / (x1 - x2);
                let a2 = (d01 - d12) / (x0 - x2);
                let a1 = d01 - a2 * (x0 + x1);
                let a0 = y0 - a1 * x0 - a2 * x0 * x0;
                (a0, a1, a2)
            };
            let (c0, c1, c2) = quad([samples[0].1.powi(2), samples[1].1.powi(2), samples[2].1.powi(2)]);
            let root = if c2.abs() < 1e-300 {
                -c0 / c1
            } else {
                let disc = c1 * c1 - 4.0 * c2 * c0;
                if disc < 0.0 {
                    continue;
                }
                let r1 = (-c1 + disc.sqrt()) / (2.0 * c2);
                let r2 = (-c1 - disc.sqrt()) / (2.0 * c2);
                if (r1 - level).abs() < (r2 - level).abs() { r1 } else { r2 }
            };
            if !(root > samples[0].0 && (root - level).abs() < delta) {
                continue;
            }
            let (m0, m1, m2) = quad([samples[0].2, samples[1].2, samples[2].2]);
            let middle = m0 + m1 * root + m2 * root * root;
            refined.push((root, middle, x.hi_source, y.lo_source));
        }
        if !refined.is_empty() {
            // Every merging pair records its own point; the break is their mean
            // level (equal to round-off where the spaces are copies of one).
            let root = refined.iter().map(|r| r.0).sum::<f64>() / refined.len() as f64;
            for &(own, middle, a_source, b_source) in &refined {
                if debug {
                    eprintln!("  fold: break {level:.12} -> {own:.12} at o {middle:.12}");
                }
                engine.critical[a_source].push((root, middle));
                engine.critical[b_source].push((root, middle));
            }
            breaks[index] = root;
            fold_ends.push(root);
        }
    }

    if debug {
        eprintln!("solid sweep: after events {:?} breaks {}", engine.counters.get(), breaks.len());
    }
    // --- Sample each band's interval ends.
    let mut pieces: Vec<Piece> = Vec::new();
    // Per band: the intervals at its bottom and top (for the level segments).
    let mut band_ends: Vec<(f64, f64, Vec<(usize, usize)>)> = Vec::new();
    for window in breaks.windows(2) {
        let (a, b) = (window[0], window[1]);
        if b - a < 1e-12 * scale {
            continue;
        }
        let mid = engine.intervals_at(0.5 * (a + b))?;
        if mid.is_empty() {
            continue;
        }
        let (band_pieces, _, _) = sample_band(&engine, a, b, &mid, &fold_ends)?;
        let first = pieces.len();
        let pairs = (0..band_pieces.len() / 2).map(|i| (first + 2 * i, first + 2 * i + 1)).collect();
        pieces.extend(band_pieces);
        band_ends.push((a, b, pairs));
    }
    if pieces.is_empty() {
        return Ok(if complement { None } else { Some(Vec::new()) });
    }
    // The clip less the sweep: the sweep must reach the clip's outer radius,
    // where the material's boundary is the circle less the sweep's spans.
    let top = engine.clip.radius[1];
    if complement && !band_ends.iter().any(|(_, b, pairs)| !pairs.is_empty() && (b - top).abs() < 1e-12 * scale) {
        return Ok(None);
    }
    if debug {
        eprintln!("solid sweep: after bands {:?}", engine.counters.get());
        for (k, critical) in engine.critical.iter().enumerate() {
            eprintln!("  source {k} {:?}: critical {:?}", engine.sources[k], critical);
        }
    }

    // --- One value per interval end at each break. The band below and the band
    //     above read an end that continues across a break from their own
    //     sources, at a level found only to the flicker cluster; the two agree to
    //     far below any feature but not to the bit, and a sliver of level segment
    //     between them is an edge no solid should carry. Snap every end at a level
    //     to its cluster's first value (ends of one interval meeting at a tip
    //     included).
    let snap_length = 1e-5 * scale;
    let mut break_levels: Vec<f64> = band_ends.iter().flat_map(|e| [e.0, e.1]).collect();
    break_levels.sort_by(|a, b| a.total_cmp(b));
    break_levels.dedup_by(|b, a| (*b - *a).abs() < 1e-12 * scale);
    for &level in &break_levels {
        let tolerance = if engine.angular { snap_length / level.max(1e-12) } else { snap_length };
        let mut ends: Vec<(usize, bool)> = Vec::new();
        for (index, piece) in pieces.iter().enumerate() {
            if (piece.points[0].0 - level).abs() < 1e-12 * scale {
                ends.push((index, false));
            }
            if (piece.points.last().expect("nonempty").0 - level).abs() < 1e-12 * scale {
                ends.push((index, true));
            }
        }
        let value = |pieces: &Vec<Piece>, (index, last): (usize, bool)| {
            if last { pieces[index].points.last().expect("nonempty").1 } else { pieces[index].points[0].1 }
        };
        for i in 0..ends.len() {
            let anchor = value(&pieces, ends[i]);
            for j in i + 1..ends.len() {
                let other = value(&pieces, ends[j]);
                let d = engine.o_difference(other, anchor);
                if d.abs() < tolerance && d != 0.0 {
                    let (index, last) = ends[j];
                    let target = other - d;
                    let points = &mut pieces[index].points;
                    if last {
                        points.last_mut().expect("nonempty").1 = target;
                    } else {
                        points[0].1 = target;
                    }
                }
            }
        }
    }

    // --- Level segments: where the intervals above and below a level differ.
    let mut all_levels: Vec<f64> = band_ends.iter().flat_map(|e| [e.0, e.1]).collect();
    all_levels.sort_by(|a, b| a.total_cmp(b));
    all_levels.dedup_by(|b, a| (*b - *a).abs() < 1e-12 * scale);
    for &level in &all_levels {
        let mut below: Vec<(f64, f64)> = Vec::new();
        let mut above: Vec<(f64, f64)> = Vec::new();
        for (a, b, pairs) in &band_ends {
            for &(lo, hi) in pairs {
                let (lo, hi) = (&pieces[lo].points, &pieces[hi].points);
                if (b - level).abs() < 1e-12 * scale {
                    below.push((lo.last().expect("nonempty").1, hi.last().expect("nonempty").1));
                }
                if (a - level).abs() < 1e-12 * scale {
                    above.push((lo[0].1, hi[0].1));
                }
            }
        }
        let tolerance = if engine.angular { 1e-9 * scale / level.max(1e-12) } else { 1e-9 * scale };
        // At the outer radius the material is the circle less the sweep's
        // spans (the symmetric difference with the whole circle above).
        if complement && (level - top).abs() < 1e-12 * scale {
            above = vec![(0.0, TAU)];
        }
        for (lo, hi) in symmetric_difference(&below, &above, engine.angular, tolerance) {
            let steps = 2;
            pieces.push(Piece {
                points: (0..=steps)
                    .map(|k| (level, lo + (hi - lo) * k as f64 / steps as f64))
                    .collect(),
                sigma: (0..=steps).map(|k| k as f64 / steps as f64).collect(),
                level_segment: true,
            });
        }
    }

    if brep_geometry::env_read::var("BREP_DEBUG_SOLID_SWEEP").is_ok() {
        eprintln!("solid sweep: breaks {breaks:?}");
        for piece in &pieces {
            let a = piece.points[0];
            let b = *piece.points.last().expect("nonempty");
            eprintln!(
                "  piece {} ({:.9}, {:.9}) -> ({:.9}, {:.9}) n={}",
                if piece.level_segment { "LEVEL" } else { "edge " },
                a.0, a.1, b.0, b.1, piece.points.len()
            );
            if brep_geometry::env_read::var("BREP_DEBUG_SOLID_SWEEP").as_deref() == Ok("2") {
                for p in piece.points.iter().take(6) {
                    eprintln!("      {:.12} {:.12}", p.0, p.1);
                }
            }
        }
    }
    // --- At a crest the walls have met: the top arc is no boundary of what stays.
    if let Some(level) = crest {
        pieces.retain(|piece| !(piece.level_segment && (piece.points[0].0 - level).abs() < 1e-9 * scale));
    }
    // --- Assemble loops and build the bodies.
    let loops = assemble_loops(&engine, pieces)?;
    // The material is one region round the axis, or it is not built here.
    if complement && loops.len() != 1 {
        return Ok(None);
    }
    let mut bodies = Vec::new();
    for pieces in loops {
        bodies.push(build_body(&engine, &pieces)?);
    }
    if crest.is_some() {
        let [kept] = bodies.as_slice() else {
            return Err(refuse("whole_level", "what stays below the crest is not one body".into()));
        };
        if kept_only {
            return Ok(Some(bodies));
        }
        return clip_less(clip, frame_base(&engine), kept).map(Some);
    }
    Ok(Some(bodies))
}

/// Replace a screw loft's side surfaces and helical edges by quintic splines
/// through the exact screw and its first two derivatives. A cubic interpolant
/// through `segments + 1` sections misses a turn by h⁴; these by h⁶, which is
/// what lets a long fine thread be built with few spans. Sections, caps and
/// parameters are the loft's, so the trims stay as they are.
/// What the screw carry reads of its sweep: the screw's axis, the sweep's scale, and the order
/// of the lean carry.
struct ScrewAxis {
    origin: Vec3,
    ez: Vec3,
    scale: f64,
    order: usize,
    /// A profile drawn in a half-plane through the axis (`screw_profile_brep`): the half-plane's
    /// radial direction and the profile's heights along the axis, where a row's end sections lie
    /// (the level engine's sections lie square to the axis instead).
    meridian: Option<(Vec3, [f64; 2])>,
}

impl ScrewAxis {
    fn of(engine: &Engine) -> ScrewAxis {
        ScrewAxis { origin: engine.clip.axis_origin, ez: engine.frame.ez, scale: engine.scale, order: lean_carry_order(engine), meridian: None }
    }
}

/// The solid a closed profile sweeps when screwed about an axis it lies beside: the profile,
/// drawn in a plane through the axis, turned right-handed about `axis_direction` through `angle`
/// (radians, positive) while it rises `rise` along it per radian (a thread; `rise` 0 is the
/// revolution). The walls are the profile carried along the screw, lofted through its sections and
/// re-carried to high order (the threads' own construction); a long screw is built a few turns at a
/// time and stacked. Refused where the profile reaches the axis, leaves the plane through it, or
/// meets its own next turn (its height along the axis at least the rise of a turn) when the screw
/// turns more than once.
pub fn screw_profile_brep(profile: &[NurbsCurve], axis_origin: Vec3, axis_direction: Vec3, rise: f64, angle: f64) -> Result<BrepSolid, KernelRefusal> {
    let bad = |what: &'static str, message: &str| KernelRefusal::input(KernelStage::Collect, what, format!("screwProfile: {message}"));
    let ez = axis_direction.normalized().map_err(|_| bad("screw_axis", "the axis has no direction"))?;
    if !(angle.is_finite() && angle > 0.0 && rise.is_finite()) {
        return Err(bad("screw_motion", "the angle must be positive and the rise finite"));
    }
    if angle > 1e4 * TAU {
        return Err(bad("screw_motion", "more than ten thousand turns"));
    }
    if profile.is_empty() {
        return Err(bad("screw_profile", "no profile"));
    }
    if rise == 0.0 {
        return revolve_profile_brep_seamed(profile, axis_origin, ez, angle).map_err(|e| bad("screw_revolve", &e));
    }
    // A profile of one closed curve (a circle) is lofted as its two halves.
    let halves;
    let profile = if let [closed] = profile {
        let [t0, t1] = closed.domain().map_err(|e| bad("screw_profile", &e))?;
        let (a, b) = closed.split(0.5 * (t0 + t1)).map_err(|e| bad("screw_profile", &e))?;
        halves = [a, b];
        &halves[..]
    } else {
        profile
    };
    // The profile's reach: its distance from the axis, its height along it, its plane.
    let mut samples = Vec::new();
    for curve in profile {
        let [t0, t1] = curve.domain().map_err(|e| bad("screw_profile", &e))?;
        for k in 0..=64 {
            samples.push(curve.evaluate(t0 + (t1 - t0) * k as f64 / 64.0).map_err(|e| bad("screw_profile", &e))?);
        }
    }
    let local = |x: Vec3| {
        let d = x.sub(axis_origin);
        let h = d.dot(ez);
        (d.sub(ez.scale(h)), h)
    };
    // The scale is the profile's own: its farthest reach from the axis and its height, not
    // where along the axis its origin was given.
    let (mut rho_min, mut rho_max, mut h0, mut h1) = (f64::INFINITY, 0.0f64, f64::INFINITY, f64::NEG_INFINITY);
    for &x in &samples {
        let (radial, h) = local(x);
        rho_min = rho_min.min(radial.length());
        rho_max = rho_max.max(radial.length());
        h0 = h0.min(h);
        h1 = h1.max(h);
    }
    let scale = rho_max.max(h1 - h0).max(1e-300);
    let radial_dir = samples.iter().map(|&x| local(x).0).find(|radial| radial.length() > 1e-6 * scale).and_then(|radial| radial.normalized().ok());
    if !(rho_min > 1e-9 * scale) {
        return Err(bad("screw_profile_axis", "the profile reaches the screw's axis"));
    }
    let normal = ez.cross(radial_dir.ok_or_else(|| bad("screw_profile", "the profile has no extent"))?);
    if samples.iter().any(|&x| { let (radial, _) = local(x); radial.dot(normal).abs() > 1e-9 * scale || radial.dot(normal.cross(ez)) < 0.0 }) {
        return Err(bad("screw_profile_plane", "the profile does not lie in one half-plane through the axis"));
    }
    if angle > TAU * (1.0 + 1e-12) && (h1 - h0) >= TAU * rise.abs() * (1.0 - 1e-12) {
        return Err(bad("screw_turns_collide", "the profile meets its own next turn: it is at least as tall as the rise of one turn"));
    }
    let axis = ScrewAxis { origin: axis_origin, ez, scale, order: LEAN_CARRY_ORDER, meridian: Some((radial_dir.expect("checked above"), [h0, h1])) };
    let per_turn = if lean_walls_on() { LEAN_CARRY_PER_TURN } else { 48.0 };
    let rows = (angle / TAU / TURNS_PER_ROW).round().max(1.0) as usize;
    let span = angle / rows as f64;
    let sections = ((span / TAU * per_turn).ceil() as usize).max(8) + 1;
    let mut lofted = Vec::with_capacity(sections);
    for k in 0..sections {
        let turn = span * k as f64 / (sections - 1) as f64;
        let lift = ez.scale(rise * turn);
        let moved: Vec<NurbsCurve> = profile.iter().map(|curve| transform_curve(curve, |x| rotate(x, axis_origin, ez, turn).add(lift))).collect::<Result<_, _>>()?;
        lofted.push(moved);
    }
    // (A screw so steep that its sections barely leave their own planes, a lead angle past some
    // 84°, is refused by the loft's own test of each section's advance, by name.)
    let mut body = loft_profile_brep(&lofted)?;
    carry_along_screw(&mut body, &axis, rise, span, sections - 1)?;
    if rows > 1 {
        body = stack_screw_rows(&body, &axis, rise, span, sections - 1, rows)?;
    }
    if let Some(issue) = body.validate().first() {
        return Err(KernelRefusal::unsupported(KernelStage::Fragment, "screw_profile_invalid", format!("screwProfile: the screwed profile is not valid: {issue:?}")));
    }
    Ok(body)
}

pub(crate) struct LevelScrew {
    pub solid: BrepSolid,
    pub stations: usize,
    pub unit_error: f64,
    pub volume: f64,
}

/// Carry a simple section square to a straight screw axis. Each height is
/// visited once. The transverse spline is the same linear map on the entire
/// section, so keeping it close to a rotation also keeps the section simple.
pub(crate) fn sweep_level_screw(
    profile: &[NurbsCurve],
    origin: Vec3,
    direction: Vec3,
    length: f64,
    angle: f64,
    reach: f64,
    wall_budget: f64,
) -> Option<LevelScrew> {
    let turns = angle.abs() / TAU;
    if turns > 1e4 || !(reach > 0.0 && wall_budget > 0.0) {
        return None;
    }
    let rows = (turns / TURNS_PER_ROW).ceil() as usize;
    let span = angle.abs() / rows as f64;
    let rise = length / angle;
    let axis = ScrewAxis {
        origin,
        ez: direction.scale(angle.signum()),
        scale: reach,
        order: LEAN_CARRY_ORDER,
        meridian: None,
    };
    let order = if lean_walls_on() { axis.order } else { 2 };
    // The endpoint Hermite remainder for a unit radius is bounded by
    // (step/2)^(2m+2)/(2m+2)!. The next derivative of a rotation has unit
    // norm, including after projection onto the direction of the error.
    let derivative = 2 * order + 2;
    let factorial = (1..=derivative).fold(1.0, |product, k| product * k as f64);
    let max_step = 2.0 * (factorial * wall_budget / reach).powf(1.0 / derivative as f64);
    let segments = (span / max_step.min(TAU / LEAN_CARRY_PER_TURN)).ceil().max(8.0) as usize;
    if segments > 1024 {
        return None;
    }
    let unit_error = (0.5 * span / segments as f64).powi(derivative as i32) / factorial;
    let mut sections = Vec::with_capacity(segments + 1);
    for station in 0..=segments {
        let turn = span * station as f64 / segments as f64;
        let lift = axis.ez.scale(rise * turn);
        let section = profile.iter()
            .map(|curve| transform_curve(curve, |point| rotate(point, origin, axis.ez, turn).add(lift)))
            .collect::<Result<Vec<_>, _>>().ok()?;
        sections.push(section);
    }
    let mut row = crate::loft_topology::loft_profile_brep_unscanned(&sections).ok()?;
    carry_along_screw(&mut row, &axis, rise, span, segments).ok()?;
    row.mass_properties_cache = Default::default();
    let volume = crate::mass_properties::solid_signed_volume(&row).ok()?.abs() * rows as f64;
    let solid = stack_screw_rows(&row, &axis, rise, span, segments, rows).ok()?;
    Some(LevelScrew { solid, stations: rows * segments + 1, unit_error, volume })
}

/// Whether the edge from `from` to `to` of a screw loft is carried along the screw (and then
/// whether it runs with it), or lies in a cap (`None`). A level section's carried edges rise the
/// whole height and its caps none; a meridian profile's caps can rise the whole height too, so
/// there a carried edge is the one whose end is its start carried through the span.
#[allow(clippy::too_many_arguments)]
fn carried_edge(axis: &ScrewAxis, c: f64, span: f64, from: Vec3, to: Vec3, rise: f64, height: f64, tolerance: f64) -> Option<bool> {
    if axis.meridian.is_some() {
        let carried = |a: Vec3, b: Vec3| rotate(a, axis.origin, axis.ez, span).add(axis.ez.scale(c * span)).sub(b).length() <= tolerance;
        return if carried(from, to) {
            Some(true)
        } else if carried(to, from) {
            Some(false)
        } else {
            None
        };
    }
    if (rise.abs() - height.abs()).abs() > tolerance.min(0.25 * height.abs()) {
        return None;
    }
    Some(rise * height > 0.0)
}

fn carry_along_screw(body: &mut BrepSolid, axis: &ScrewAxis, c: f64, span: f64, segments: usize) -> Result<(), KernelRefusal> {
    if lean_walls_on() {
        return carry_along_screw_to_order(body, axis, c, span, segments, axis.order);
    }
    let origin = axis.origin;
    let ez = axis.ez;
    // The six Bézier points of each span collapse to three a span, C² at the joints.
    let carry = |start: Vec3| -> Vec<Vec3> {
        let h = span / segments as f64;
        let axial = ez.scale(start.sub(origin).dot(ez));
        let radial = start.sub(origin).sub(axial);
        let at = |k: usize| {
            let angle = h * k as f64;
            let r = radial.rotate_about(ez, angle);
            let value = origin.add(axial).add(r).add(ez.scale(c * angle));
            (value, ez.cross(r).add(ez.scale(c)), r.scale(-1.0))
        };
        let piece = |k: usize| {
            let ((f0, d0, a0), (f1, d1, a1)) = (at(k), at(k + 1));
            [
                f0,
                f0.add(d0.scale(h / 5.0)),
                f0.add(d0.scale(2.0 * h / 5.0)).add(a0.scale(h * h / 20.0)),
                f1.sub(d1.scale(2.0 * h / 5.0)).add(a1.scale(h * h / 20.0)),
                f1.sub(d1.scale(h / 5.0)),
                f1,
            ]
        };
        let mut points = Vec::with_capacity(3 * segments + 3);
        let first = piece(0);
        points.extend_from_slice(&first[..3]);
        for k in 0..segments - 1 {
            let (here, next) = (piece(k), piece(k + 1));
            points.push(here[3]);
            points.push(here[4].scale(2.0).sub(here[3]));
            points.push(next[2]);
        }
        let last = piece(segments - 1);
        points.extend_from_slice(&last[3..]);
        points
    };
    let knots = |lo: f64, hi: f64| -> Vec<f64> {
        let mut knots = vec![lo; 6];
        for k in 1..segments {
            knots.extend([lo + (hi - lo) * k as f64 / segments as f64; 3]);
        }
        knots.extend([hi; 6]);
        knots
    };
    let point = |p: &crate::Vec4| Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w);
    let moved = |p: &crate::Vec4, angle: f64| -> Vec3 {
        rotate(point(p), origin, ez, angle).add(ez.scale(c * angle))
    };
    let tolerance = 1e-7 * axis.scale;
    for face in body.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        let rows = &face.surface.control_points;
        if rows[0].len() != segments + 1 {
            continue; // a cap
        }
        // The loft's columns must already be this screw, from section to section.
        if rows.iter().any(|row| moved(&row[0], span).sub(point(&row[segments])).length() > tolerance) {
            return Err(refuse("screw_loft", "a lofted wall does not follow the screw".into()));
        }
        let lifted: Vec<Vec<crate::Vec4>> = rows
            .iter()
            .map(|row| {
                let w = row[0].w;
                carry(point(&row[0])).into_iter().map(|q| crate::Vec4::from_point(q, w)).collect()
            })
            .collect();
        let v = &face.surface.knots_v;
        let (lo, hi) = (v[0], *v.last().expect("knots"));
        face.surface = crate::NurbsSurface::new(face.surface.degree_u, 5, face.surface.knots_u.clone(), knots(lo, hi), lifted)
            .or_refuse(KernelStage::Fragment, "screw_surface")?;
    }
    let height = c * span;
    let points: rustc_hash::FxHashMap<u64, Vec3> = body.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    for edge in &mut body.edges {
        let (from, to) = (points[&edge.start_vertex_id], points[&edge.end_vertex_id]);
        let rise = to.sub(from).dot(ez);
        // An edge in a cap rises nothing, a carried one the whole height: told apart
        // well inside the height itself, however short the clip against its radius.
        // A meridian profile's cap can rise the whole height too: there a carried edge is
        // the one whose end is its start carried the whole span.
        let Some(forward) = carried_edge(axis, c, span, from, to, rise, height, tolerance) else {
            continue; // lies in a cap
        };
        let domain = edge.curve.domain().or_refuse(KernelStage::Fragment, "domain")?;
        let mut path = carry(if forward { from } else { to });
        if !forward {
            path.reverse();
        }
        edge.curve = NurbsCurve::new(5, knots(domain[0], domain[1]), path.into_iter().map(|q| crate::Vec4::from_point(q, 1.0)).collect())
            .or_refuse(KernelStage::Fragment, "screw_edge")?;
    }
    Ok(())
}

/// `rows` copies of `row` along the screw, each the image of the last, sharing
/// the section edges and vertices between neighbours; only the first bottom cap
/// and the last top cap stay.
/// Knots of the carry of order `m` (degree 2m + 1, C^m) over [lo, hi] in
/// `segments` even spans.
fn carry_knots_of_order(lo: f64, hi: f64, segments: usize, m: usize) -> Vec<f64> {
    let degree = 2 * m + 1;
    let mut knots = vec![lo; degree + 1];
    for k in 1..segments {
        knots.extend(std::iter::repeat_n(lo + (hi - lo) * k as f64 / segments as f64, m + 1));
    }
    knots.extend(std::iter::repeat_n(hi, degree + 1));
    knots
}

/// The polar form of the Bézier curve `b` at `ts` (de Casteljau with a
/// parameter of its own at each level).
fn bezier_blossom(b: &[Vec3], ts: &[f64]) -> Vec3 {
    let mut p = b.to_vec();
    for (level, &t) in ts.iter().enumerate() {
        for i in 0..p.len() - 1 - level {
            p[i] = p[i].scale(1.0 - t).add(p[i + 1].scale(t));
        }
    }
    p[0]
}

/// Control points of the C^m spline of degree 2m + 1 that matches a path and
/// its first m derivatives at `segments + 1` even steps of [0, h·segments]:
/// `jet(k)` is the path's derivatives 0..=m at step k (per unit parameter).
/// Each span is the Hermite interpolant of its two ends' jets; the spline's
/// points are the spans' polar forms at its knots (`carry_knots_of_order`), which
/// adjacent spans share where they meet to order m.
fn carry_points_of_order(jet: impl Fn(usize) -> Vec<Vec3>, h: f64, segments: usize, m: usize) -> Vec<Vec3> {
    let degree = 2 * m + 1;
    let binomial = |n: usize, k: usize| -> f64 { (0..k).fold(1.0, |acc, i| acc * (n - i) as f64 / (i + 1) as f64) };
    // (n - k)!/n!, the factor from a k-th derivative to a k-th difference.
    let falling = |k: usize| -> f64 { (0..k).fold(1.0, |acc, i| acc / (degree - i) as f64) };
    let bezier = |k: usize| -> Vec<Vec3> {
        let (start, end) = (jet(k), jet(k + 1));
        let mut b = vec![Vec3::new(0.0, 0.0, 0.0); degree + 1];
        for j in 0..=m {
            let scale = h.powi(j as i32) * falling(j);
            // Δ^j b_0 = start_j·scale, so b_j = Σ_i C(j, i) Δ^i b_0.
            let mut front = start[j].scale(scale);
            for i in 0..j {
                // Δ^j b_0 = Σ_i (-1)^(j-i) C(j, i) b_i
                let sign = if (j - i) % 2 == 0 { 1.0 } else { -1.0 };
                front = front.sub(b[i].scale(sign * binomial(j, i)));
            }
            b[j] = front;
            // ∇^j b_n = Σ_i (-1)^i C(j, i) b_(n-i) = end_j·scale.
            let mut back = end[j].scale(scale);
            for i in 0..j {
                let sign = if i % 2 == 0 { 1.0 } else { -1.0 };
                back = back.sub(b[degree - i].scale(sign * binomial(j, i)));
            }
            b[degree - j] = back.scale(if j % 2 == 0 { 1.0 } else { -1.0 });
        }
        b
    };
    let spans: Vec<Vec<Vec3>> = (0..segments).map(bezier).collect();
    // Knots in units of a span.
    let knots = carry_knots_of_order(0.0, segments as f64, segments, m);
    let count = knots.len() - degree - 1;
    (0..count)
        .map(|i| {
            let args = &knots[i + 1..=i + degree];
            let k = (args[0].floor() as usize).min(segments - 1);
            let local: Vec<f64> = args.iter().map(|t| t - k as f64).collect();
            bezier_blossom(&spans[k], &local)
        })
        .collect()
}

/// `carry_along_screw` to order `m`: each wall's columns and each carried edge
/// as the C^m spline of degree 2m + 1 through the exact screw and m of its
/// derivatives at `segments + 1` turns.
fn carry_along_screw_to_order(body: &mut BrepSolid, axis: &ScrewAxis, c: f64, span: f64, segments: usize, m: usize) -> Result<(), KernelRefusal> {
    let origin = axis.origin;
    let ez = axis.ez;
    let degree = 2 * m + 1;
    let h = span / segments as f64;
    let carry = |start: Vec3| -> Vec<Vec3> {
        let axial = ez.scale(start.sub(origin).dot(ez));
        let radial = start.sub(origin).sub(axial);
        let jet = |k: usize| -> Vec<Vec3> {
            let angle = h * k as f64;
            let mut out = Vec::with_capacity(m + 1);
            out.push(origin.add(axial).add(radial.rotate_about(ez, angle)).add(ez.scale(c * angle)));
            for j in 1..=m {
                // The j-th derivative of the turned radius is the radius turned a further j quarter turns.
                let turned = radial.rotate_about(ez, angle + j as f64 * std::f64::consts::FRAC_PI_2);
                out.push(if j == 1 { turned.add(ez.scale(c)) } else { turned });
            }
            out
        };
        carry_points_of_order(jet, h, segments, m)
    };
    let point = |p: &crate::Vec4| Vec3::new(p.x / p.w, p.y / p.w, p.z / p.w);
    let moved = |p: &crate::Vec4, angle: f64| -> Vec3 { rotate(point(p), origin, ez, angle).add(ez.scale(c * angle)) };
    let tolerance = 1e-7 * axis.scale;
    for face in body.shells.iter_mut().flat_map(|shell| &mut shell.faces) {
        let rows = &face.surface.control_points;
        if rows[0].len() != segments + 1 {
            continue; // a cap
        }
        if rows.iter().any(|row| moved(&row[0], span).sub(point(&row[segments])).length() > tolerance) {
            return Err(refuse("screw_loft", "a lofted wall does not follow the screw".into()));
        }
        let lifted: Vec<Vec<crate::Vec4>> = rows
            .iter()
            .map(|row| {
                let w = row[0].w;
                carry(point(&row[0])).into_iter().map(|q| crate::Vec4::from_point(q, w)).collect()
            })
            .collect();
        let v = &face.surface.knots_v;
        let (lo, hi) = (v[0], *v.last().expect("knots"));
        face.surface = crate::NurbsSurface::new(face.surface.degree_u, degree, face.surface.knots_u.clone(), carry_knots_of_order(lo, hi, segments, m), lifted)
            .or_refuse(KernelStage::Fragment, "screw_surface")?;
    }
    let height = c * span;
    let points: rustc_hash::FxHashMap<u64, Vec3> = body.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    for edge in &mut body.edges {
        let (from, to) = (points[&edge.start_vertex_id], points[&edge.end_vertex_id]);
        let rise = to.sub(from).dot(ez);
        let Some(forward) = carried_edge(axis, c, span, from, to, rise, height, tolerance) else {
            continue; // lies in a cap
        };
        let domain = edge.curve.domain().or_refuse(KernelStage::Fragment, "domain")?;
        let mut path = carry(if forward { from } else { to });
        if !forward {
            path.reverse();
        }
        edge.curve = NurbsCurve::new(
            degree,
            carry_knots_of_order(domain[0], domain[1], segments, m),
            path.into_iter().map(|q| crate::Vec4::from_point(q, 1.0)).collect(),
        )
        .or_refuse(KernelStage::Fragment, "screw_edge")?;
    }
    Ok(())
}

/// Control points a carried wall has along the screw, in `segments` spans.
fn carried_columns(axis: &ScrewAxis, segments: usize) -> usize {
    if lean_walls_on() {
        (axis.order + 1) * (segments + 1)
    } else {
        3 * segments + 3
    }
}

fn stack_screw_rows(
    row: &BrepSolid,
    axis: &ScrewAxis,
    c: f64,
    span: f64,
    segments: usize,
    rows: usize,
) -> Result<BrepSolid, KernelRefusal> {
    let origin = axis.origin;
    let ez = axis.ez;
    let moved = |x: Vec3, copy: usize| -> Vec3 {
        let angle = span * copy as f64;
        rotate(x, origin, ez, angle).add(ez.scale(c * angle))
    };
    let tolerance = 1e-7 * axis.scale;
    let height = |x: Vec3| x.sub(origin).dot(ez);
    let points: rustc_hash::FxHashMap<u64, Vec3> = row.vertices.iter().map(|vertex| (vertex.id, vertex.point)).collect();
    let (mut low, mut high) = (f64::INFINITY, f64::NEG_INFINITY);
    for vertex in &row.vertices {
        low = low.min(height(vertex.point));
        high = high.max(height(vertex.point));
    }
    let (bottom, top) = if c * span > 0.0 { (low, high) } else { (high, low) };
    // Where a row's end sections lie: at its lowest and highest level, or (a meridian profile)
    // in the half-plane it starts in and the one it ends in, within the profile's heights there.
    let on_end = |x: Vec3, level: f64| -> bool {
        match axis.meridian {
            None => (height(x) - level).abs() <= tolerance,
            Some((radial, [h0, h1])) => {
                let (turn, rise) = if level == bottom { (0.0, 0.0) } else { (span, c * span) };
                let r = radial.rotate_about(ez, turn);
                let across = ez.cross(r);
                let d = x.sub(origin);
                let h = height(x) - rise;
                d.dot(across).abs() <= tolerance && d.dot(r) > 0.0 && h >= h0 - tolerance && h <= h1 + tolerance
            }
        }
    };
    let at = |id: u64, level: f64| on_end(points[&id], level);
    let in_level = |edge: &crate::topology::EdgeRecord, level: f64| at(edge.start_vertex_id, level) && at(edge.end_vertex_id, level);
    // Each bottom vertex and edge of a copy is a top one of the copy before.
    let mut vertex_below: rustc_hash::FxHashMap<u64, u64> = Default::default();
    for vertex in row.vertices.iter().filter(|vertex| at(vertex.id, bottom)) {
        let up = moved(vertex.point, 1);
        let below = row.vertices.iter().find(|other| at(other.id, top) && other.point.sub(up).length() <= tolerance);
        let Some(below) = below else { return Err(refuse("screw_rows", "a row's section does not meet the next".into())) };
        vertex_below.insert(vertex.id, below.id);
    }
    let mut edge_below: rustc_hash::FxHashMap<u64, u64> = Default::default();
    for edge in row.edges.iter().filter(|edge| in_level(edge, bottom)) {
        let ends = (vertex_below[&edge.start_vertex_id], vertex_below[&edge.end_vertex_id]);
        let below = row.edges.iter().find(|other| in_level(other, top) && (other.start_vertex_id, other.end_vertex_id) == ends);
        let Some(below) = below else { return Err(refuse("screw_rows", "a row's section edge does not meet the next".into())) };
        edge_below.insert(edge.id, below.id);
    }
    let face_ids = row.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| {
        std::iter::once(face.id).chain(face.loops.iter().flat_map(|l| std::iter::once(l.id).chain(l.coedges.iter().map(|c| c.id))))
    });
    let stride = row
        .vertices
        .iter()
        .map(|v| v.id)
        .chain(row.edges.iter().map(|e| e.id))
        .chain(face_ids)
        .max()
        .unwrap_or(0)
        + 1;
    let vertex_id = |id: u64, copy: usize| match vertex_below.get(&id) {
        Some(&below) if copy > 0 => below + stride * (copy as u64 - 1),
        _ => id + stride * copy as u64,
    };
    let edge_id = |id: u64, copy: usize| match edge_below.get(&id) {
        Some(&below) if copy > 0 => below + stride * (copy as u64 - 1),
        _ => id + stride * copy as u64,
    };
    let is_cap = |face: &crate::FaceRecord| face.surface.control_points[0].len() != carried_columns(axis, segments);
    let cap_level = |face: &crate::FaceRecord, level: f64| {
        face.loops.iter().flat_map(|l| &l.coedges).all(|coedge| {
            row.edges.iter().find(|edge| edge.id == coedge.edge_id).is_some_and(|edge| in_level(edge, level))
        })
    };
    let mut stacked = row.clone();
    stacked.mass_properties_cache = Default::default();
    stacked.vertices.clear();
    stacked.edges.clear();
    for shell in &mut stacked.shells {
        shell.faces.clear();
    }
    for copy in 0..rows {
        for vertex in &row.vertices {
            if copy == 0 || !vertex_below.contains_key(&vertex.id) {
                stacked.vertices.push(crate::topology::VertexRecord { id: vertex_id(vertex.id, copy), point: moved(vertex.point, copy) });
            }
        }
        for edge in &row.edges {
            if copy == 0 || !edge_below.contains_key(&edge.id) {
                stacked.edges.push(crate::topology::EdgeRecord {
                    id: edge_id(edge.id, copy),
                    curve: transform_curve(&edge.curve, |x| moved(x, copy))?,
                    t0: edge.t0,
                    t1: edge.t1,
                    start_vertex_id: vertex_id(edge.start_vertex_id, copy),
                    end_vertex_id: vertex_id(edge.end_vertex_id, copy),
                    degenerate: edge.degenerate,
                    name: edge.name.clone(),
                });
            }
        }
        for (target, shell) in stacked.shells.iter_mut().zip(&row.shells) {
            for face in &shell.faces {
                if is_cap(face) && !((copy == 0 && cap_level(face, bottom)) || (copy + 1 == rows && cap_level(face, top))) {
                    continue;
                }
                let control_points = face
                    .surface
                    .control_points
                    .iter()
                    .map(|line| {
                        line.iter()
                            .map(|p| {
                                let w = p.w;
                                crate::Vec4::from_point(moved(Vec3::new(p.x / w, p.y / w, p.z / w), copy), w)
                            })
                            .collect()
                    })
                    .collect();
                let surface = crate::NurbsSurface::new(
                    face.surface.degree_u,
                    face.surface.degree_v,
                    face.surface.knots_u.clone(),
                    face.surface.knots_v.clone(),
                    control_points,
                )
                .or_refuse(KernelStage::Fragment, "screw_rows")?;
                let mut copied = face.clone();
                copied.surface = surface;
                copied.id += stride * copy as u64;
                for loop_record in &mut copied.loops {
                    loop_record.id += stride * copy as u64;
                    for coedge in &mut loop_record.coedges {
                        coedge.id += stride * copy as u64;
                        coedge.edge_id = edge_id(coedge.edge_id, copy);
                    }
                }
                target.faces.push(copied);
            }
        }
    }
    let issues = stacked.validate();
    if issues.iter().any(|issue| issue.severity == "error") {
        return Err(refuse("screw_rows", format!("the stacked thread is invalid: {issues:?}")));
    }
    Ok(stacked)
}

/// Where the clip's solid starts, on its axis.
fn frame_base(engine: &Engine) -> Vec3 {
    engine.frame.world([0.0, 0.0, engine.clip.axial[0]])
}

/// The whole clip cylinder with `kept` taken out of it.
fn clip_less(clip: &SweepClip, base: Vec3, kept: &BrepSolid) -> Result<Vec<BrepSolid>, KernelRefusal> {
    let direction = clip.axis_direction.normalized().or_refuse(KernelStage::Collect, "clip_axis")?;
    let cylinder = crate::make_cylinder_brep(base, direction, clip.radius[1], clip.axial[1] - clip.axial[0])
        .or_refuse(KernelStage::Fragment, "clip_cylinder")?;
    if thread_rows_on() {
        if let Some(direct) = clip_less_direct(&cylinder, base, direction, kept)? {
            return Ok(vec![direct]);
        }
    }
    let r = crate::boolean_operation(&cylinder, kept, crate::BooleanOperation::Subtract, &Default::default())?;
    Ok(vec![r])
}

/// `cylinder` with `kept` taken out, where `kept` runs from cap to cap inside
/// the wall: nothing crosses, so the result is written down: `kept`'s end loops
/// become holes in the caps and its sides turn inside out. `None` when the
/// bodies are not that shape; the caller takes the boolean then.
fn clip_less_direct(
    cylinder: &BrepSolid,
    base: Vec3,
    direction: Vec3,
    kept: &BrepSolid,
) -> Result<Option<BrepSolid>, KernelRefusal> {
    if kept.shells.len() != 1 || cylinder.shells.len() != 1 {
        return Ok(None);
    }
    let mut stride = 0;
    for shell in &cylinder.shells {
        for face in &shell.faces {
            stride = stride.max(face.id);
            for loop_record in &face.loops {
                stride = stride.max(loop_record.id);
                stride = loop_record.coedges.iter().fold(stride, |m, c| m.max(c.id));
            }
        }
    }
    stride = cylinder.vertices.iter().fold(stride, |m, v| m.max(v.id));
    stride = cylinder.edges.iter().fold(stride, |m, e| m.max(e.id)) + 1;
    let corners = |surface: &crate::NurbsSurface| -> Result<([f64; 4], [Vec3; 3]), String> {
        let (u0, u1) = (surface.knots_u[0], *surface.knots_u.last().ok_or("knots")?);
        let (v0, v1) = (surface.knots_v[0], *surface.knots_v.last().ok_or("knots")?);
        Ok(([u0, u1, v0, v1], [surface.evaluate(u0, v0)?, surface.evaluate(u1, v0)?, surface.evaluate(u0, v1)?]))
    };
    let mut result = cylinder.clone();
    result.mass_properties_cache = Default::default();
    result.genus = 1;
    result.vertices.extend(kept.vertices.iter().map(|v| crate::topology::VertexRecord { id: v.id + stride, point: v.point }));
    for edge in &kept.edges {
        let mut edge = edge.clone();
        edge.id += stride;
        edge.start_vertex_id += stride;
        edge.end_vertex_id += stride;
        result.edges.push(edge);
    }
    let mut holes = 0;
    let turned = |loop_record: &crate::topology::LoopRecord| -> Result<crate::topology::LoopRecord, KernelRefusal> {
        let mut coedges = Vec::with_capacity(loop_record.coedges.len());
        for coedge in loop_record.coedges.iter().rev() {
            coedges.push(crate::topology::CoedgeRecord {
                id: coedge.id + stride,
                edge_id: coedge.edge_id + stride,
                forward: !coedge.forward,
                pcurve: coedge.pcurve.reversed().or_refuse(KernelStage::Fragment, "clip_less_pcurve")?,
            });
        }
        Ok(crate::topology::LoopRecord { id: loop_record.id + stride, coedges })
    };
    for face in &kept.shells[0].faces {
        let mut loops = Vec::with_capacity(face.loops.len());
        for loop_record in &face.loops {
            loops.push(turned(loop_record)?);
        }
        if !face.surface.is_affine().unwrap_or(false) {
            result.shells[0].faces.push(crate::FaceRecord {
                id: face.id + stride,
                surface: face.surface.clone(),
                same_sense: !face.same_sense,
                loops,
                name: face.name.clone(),
            });
            continue;
        }
        // An end: its loops are holes in the cap at its height, read in that cap's chart.
        let (from_box, from) = corners(&face.surface).or_refuse(KernelStage::Fragment, "clip_less_chart")?;
        let height = from[0].sub(base).dot(direction);
        let mut caps = result.shells[0].faces.iter_mut().filter(|cap| {
            cap.surface.is_affine().unwrap_or(false)
                && cap.surface.evaluate(cap.surface.knots_u[0], cap.surface.knots_v[0]).is_ok_and(|p| (p.sub(base).dot(direction) - height).abs() < 1e-9 * (1.0 + height.abs()))
        });
        let (Some(cap), None) = (caps.next(), caps.next()) else { return Ok(None) };
        let (to_box, to) = corners(&cap.surface).or_refuse(KernelStage::Fragment, "clip_less_chart")?;
        let (eu, ev) = (to[1].sub(to[0]), to[2].sub(to[0]));
        if eu.dot(ev).abs() > 1e-9 * eu.length() * ev.length() {
            return Ok(None);
        }
        let chart = |p: Vec3| {
            let d = p.sub(to[0]);
            [
                to_box[0] + (to_box[1] - to_box[0]) * d.dot(eu) / eu.dot(eu),
                to_box[2] + (to_box[3] - to_box[2]) * d.dot(ev) / ev.dot(ev),
            ]
        };
        let source = |a: f64, b: f64| from[0].add(from[1].sub(from[0]).scale(a)).add(from[2].sub(from[0]).scale(b));
        let (origin, across, up) = (chart(source(0.0, 0.0)), chart(source(1.0, 0.0)), chart(source(0.0, 1.0)));
        for loop_record in &mut loops {
            for coedge in &mut loop_record.coedges {
                let curve = &coedge.pcurve;
                let control_points = curve
                    .control_points
                    .iter()
                    .map(|p| {
                        let a = (p.x / p.w - from_box[0]) / (from_box[1] - from_box[0]);
                        let b = (p.y / p.w - from_box[2]) / (from_box[3] - from_box[2]);
                        let x = origin[0] + a * (across[0] - origin[0]) + b * (up[0] - origin[0]);
                        let y = origin[1] + a * (across[1] - origin[1]) + b * (up[1] - origin[1]);
                        crate::Vec4 { x: x * p.w, y: y * p.w, z: p.z, w: p.w }
                    })
                    .collect();
                coedge.pcurve = NurbsCurve::new(curve.degree, curve.knots.clone(), control_points)
                    .or_refuse(KernelStage::Fragment, "clip_less_pcurve")?;
            }
        }
        cap.loops.extend(loops);
        holes += 1;
    }
    if holes != 2 || result.validate().iter().any(|issue| issue.severity == "error") {
        return Ok(None);
    }
    Ok(Some(result))
}

/// The level above which a screw's sweep covers every angle, up to the clip,
/// when the material between its turns narrows to nothing there; `None` when
/// the sweep leaves something at the clip's edge.
fn crest_level(engine: &Engine) -> Result<Option<f64>, KernelRefusal> {
    let whole = |level: f64| -> Result<bool, KernelRefusal> {
        match engine.intervals_at(level) {
            Ok(_) => Ok(false),
            Err(error) if error.message.contains(WHOLE_LEVEL) => Ok(true),
            Err(error) => Err(error),
        }
    };
    let [l0, l1] = engine.clip.radius;
    let scan = 64;
    let level_at = |k: usize| l0 + (l1 - l0) * k as f64 / scan as f64;
    if !whole(l1)? {
        return Ok(None);
    }
    let mut first = scan;
    while first > 0 && whole(level_at(first - 1))? {
        first -= 1;
    }
    if first == 0 {
        return Ok(None);
    }
    let (mut below, mut above) = (level_at(first - 1), level_at(first));
    for _ in 0..60 {
        let middle = 0.5 * (below + above);
        if whole(middle)? {
            above = middle;
        } else {
            below = middle;
        }
    }
    // The material must narrow to nothing there, not stop at some width. Near
    // the end the walls have already crossed unseen (the oracle stops seeing the
    // gap a little past the crest), so the crest is where the gap, measured
    // well below, extrapolates to zero.
    let gap = |level: f64| -> Result<f64, KernelRefusal> {
        Ok(TAU - engine.intervals_at(level)?.iter().map(|interval| interval.hi - interval.lo).sum::<f64>())
    };
    let step = 4e-5 * (l1 - l0);
    let (x0, x1, x2) = (below - 3.0 * step, below - 2.0 * step, below - step);
    let (g0, g1, g2) = (gap(x0)?, gap(x1)?, gap(x2)?);
    if !(g2 > 0.0 && g1 > g2 && g0 > g1) || g2 > 16.0 * (g1 - g2) {
        return Ok(None);
    }
    let curve = |x: f64| {
        g0 * (x - x1) * (x - x2) / ((x0 - x1) * (x0 - x2))
            + g1 * (x - x0) * (x - x2) / ((x1 - x0) * (x1 - x2))
            + g2 * (x - x0) * (x - x1) / ((x2 - x0) * (x2 - x1))
    };
    let (mut lo, mut hi) = (x2, below + step);
    if curve(hi) > 0.0 {
        return Ok(None);
    }
    for _ in 0..80 {
        let middle = 0.5 * (lo + hi);
        if curve(middle) > 0.0 {
            lo = middle;
        } else {
            hi = middle;
        }
    }
    Ok(Some(0.5 * (lo + hi)))
}

/// The one critical level of any source strictly inside (a, b), when no
/// other critical lies within twice the snap's reach of it (so the snap would
/// name it and no other).
fn lone_critical_inside(engine: &Engine, a: f64, b: f64, scale: f64) -> Option<f64> {
    let mut inside = engine.critical.iter().flatten().map(|critical| critical.0).filter(|&level| level > a && level < b);
    let c = inside.next()?;
    if engine.critical.iter().flatten().any(|critical| critical.0 != c && (critical.0 - c).abs() < 2e-5 * scale) {
        return None;
    }
    if inside.any(|level| level != c) {
        return None;
    }
    Some(c)
}

fn find_events(
    engine: &Engine,
    a: f64,
    sa: &[Interval],
    b: f64,
    sb: &[Interval],
    breaks: &mut Vec<f64>,
    depth: usize,
) -> Result<(), KernelRefusal> {
    if compatible(engine, sa, sb) {
        return Ok(());
    }
    if depth <= 2 && brep_geometry::env_read::var("BREP_DEBUG_SOLID_SWEEP").is_ok() {
        let summary = |s: &[Interval]| -> Vec<(usize, usize, f64, f64)> {
            s.iter().map(|x| (x.lo_source, x.hi_source, (x.lo * 1e4).round() / 1e4, (x.hi * 1e4).round() / 1e4)).collect()
        };
        eprintln!("  find_events depth {depth} [{a:.9}, {b:.9}] {:?}\n      -> {:?} counters {:?}", summary(sa), summary(sb), engine.counters.get());
    }
    if b - a < 1e-13 * engine.scale || depth > 60 {
        breaks.push(0.5 * (a + b));
        return Ok(());
    }
    let m = 0.5 * (a + b);
    let sm = engine.intervals_at(m)?;
    // Both halves stay incompatible only where the reading flickers; follow the
    // half that changes first and let the other be found from the scan above.
    if !compatible(engine, sa, &sm) && !compatible(engine, &sm, sb) && depth > 8 {
        breaks.push(m);
        return Ok(());
    }
    find_events(engine, a, sa, m, &sm, breaks, depth + 1)?;
    find_events(engine, m, &sm, b, sb, breaks, depth + 1)
}

/// The candidate of `source` at `level` nearest `guess` (or its critical point
/// at that level); `fallback` when the source has none there.
fn end_value(engine: &Engine, source: usize, level: f64, guess: f64, fallback: f64) -> f64 {
    let mut candidates = Vec::new();
    engine.source_candidates(source, level, &mut candidates);
    let mut options: Vec<f64> = candidates.iter().map(|c| c.0).collect();
    for critical in &engine.critical[source] {
        if (critical.0 - level).abs() < 1e-7 * engine.scale {
            options.push(critical.1);
        }
    }
    let mut best = fallback;
    let mut distance = f64::INFINITY;
    for option in options {
        let d = engine.o_difference(option, guess).abs();
        if d < distance {
            distance = d;
            best = guess + engine.o_difference(option, guess);
        }
    }
    best
}

/// Sample a band (a, b) of constant structure; return its end pieces and the
/// intervals at its bottom and top.
#[allow(clippy::type_complexity)]
fn sample_band(
    engine: &Engine,
    a: f64,
    b: f64,
    mid: &[Interval],
    fold_ends: &[f64],
) -> Result<(Vec<Piece>, Vec<(f64, f64)>, Vec<(f64, f64)>), KernelRefusal> {
    let count = mid.len();
    let n = 24usize;
    // Next to a fold the extremum Newton flickers; keep every sample at least
    // this far from a fold end (the end itself reads the fold's critical point).
    let near_fold = fold_ends.iter().any(|f| (f - a).abs() < 1e-12 * engine.scale || (f - b).abs() < 1e-12 * engine.scale);
    let n_cap = if near_fold {
        let keep = (1e-4 * engine.scale).min((b - a) / 50.0);
        // smallest σ step: (b − a)(1 − cos(π/n))/2 ≥ keep
        let ratio = (1.0 - 2.0 * keep / (b - a)).clamp(-1.0, 1.0);
        ((PI / ratio.acos()).floor() as usize).max(8)
    } else {
        192
    };
    let mut n = n.min(n_cap);
    loop {
        let sigma: Vec<f64> = (0..=n).map(|k| k as f64 / n as f64).collect();
        let level_at = |s: f64| a + (b - a) * (1.0 - (PI * s).cos()) / 2.0;
        // Track every interval from the middle sample outward.
        let mut lo = vec![vec![f64::NAN; n + 1]; count];
        let mut hi = vec![vec![f64::NAN; n + 1]; count];
        let mut lo_src = vec![vec![0usize; n + 1]; count];
        let mut hi_src = vec![vec![0usize; n + 1]; count];
        let mid_index = n / 2;
        let mid_intervals = engine.intervals_at(level_at(sigma[mid_index]))?;
        if mid_intervals.len() != count {
            return Err(refuse("band_structure", format!("the structure changes inside the band {a}..{b}")));
        }
        for (i, interval) in mid_intervals.iter().enumerate() {
            lo[i][mid_index] = interval.lo;
            hi[i][mid_index] = interval.hi;
            lo_src[i][mid_index] = interval.lo_source;
            hi_src[i][mid_index] = interval.hi_source;
        }
        for direction in [-1i64, 1] {
            let mut k = mid_index as i64 + direction;
            while k > 0 && (k as usize) < n {
                let ku = k as usize;
                let previous = (ku as i64 - direction) as usize;
                let intervals = engine.intervals_at(level_at(sigma[ku]))?;
                if intervals.len() != count {
                    return Err(refuse("band_structure", format!("the structure changes inside the band {a}..{b}")));
                }
                for i in 0..count {
                    let centre = 0.5 * (lo[i][previous] + hi[i][previous]);
                    let nearest = intervals
                        .iter()
                        .min_by(|x, y| {
                            let dx = engine.o_difference(0.5 * (x.lo + x.hi), centre).abs();
                            let dy = engine.o_difference(0.5 * (y.lo + y.hi), centre).abs();
                            dx.total_cmp(&dy)
                        })
                        .expect("nonempty");
                    let shift = engine.o_difference(nearest.lo, lo[i][previous]) - (nearest.lo - lo[i][previous]);
                    lo[i][ku] = nearest.lo + shift;
                    hi[i][ku] = nearest.hi + shift;
                    lo_src[i][ku] = nearest.lo_source;
                    hi_src[i][ku] = nearest.hi_source;
                }
                k += direction;
            }
        }
        // Ends: the same source's value at exactly the band's end levels,
        // nearest the linear extrapolation of the two nearest samples.
        for i in 0..count {
            for (end, inner, inner2, inner3, level) in [(0usize, 1usize, 2usize, 3usize, a), (n, n - 1, n - 2, n - 3, b)] {
                // A quadratic in the sample index through the three nearest samples.
                // The levels cluster as σ² at the ends, so a regular end is quadratic
                // in σ and a √ end (a tip) linear: this is exact for both, where
                // `2v₁ − v₂` misses the first by the slope times a sample spacing. A
                // source whose domain ends at this level has no candidate there, so
                // the estimate IS the end value (1e-3 on the bar swung on its edge).
                let near = |values: &Vec<f64>| 2.0 * values[inner] - values[inner2];
                let quadratic = |values: &Vec<f64>| 3.0 * values[inner] - 3.0 * values[inner2] + values[inner3];
                lo[i][end] = end_value(engine, lo_src[i][inner], level, near(&lo[i]), quadratic(&lo[i]));
                hi[i][end] = end_value(engine, hi_src[i][inner], level, near(&hi[i]), quadratic(&hi[i]));
            }
        }
        // Accuracy: compare the fitted ends at the σ mid-points with exact values.
        let mut worst = 0.0f64;
        let mut worst_at = (0usize, 0usize, 0usize, 0.0f64, 0.0f64);
        for i in 0..count {
            for (side, values) in [&lo[i], &hi[i]].into_iter().enumerate() {
                let points: Vec<Vec3> = (0..=n)
                    .map(|k| reduced_to_plane(engine, level_at(sigma[k]), values[k]))
                    .collect();
                let curve = fit_piece(&points)?;
                let parameters = chord_parameters(&points);
                // The end spans too: an end value is read differently from the samples.
                for k in (1..n - 1).step_by((n / 8).max(1)).chain([0, n - 1]) {
                    let s = 0.5 * (sigma[k] + sigma[k + 1]);
                    let level = level_at(s);
                    let intervals = engine.intervals_at(level)?;
                    let guess = 0.5 * (values[k] + values[k + 1]);
                    let exact = intervals
                        .iter()
                        .flat_map(|x| [x.lo, x.hi])
                        .map(|o| guess + engine.o_difference(o, guess))
                        .min_by(|x, y| (x - guess).abs().total_cmp(&(y - guess).abs()))
                        .unwrap_or(guess);
                    let truth = reduced_to_plane(engine, level, exact);
                    let bracket = (parameters[k.saturating_sub(1)], parameters[(k + 2).min(n)]);
                    let off = distance_in_bracket(&curve, truth, bracket.0, bracket.1)?;
                    if off > worst {
                        worst = off;
                        worst_at = (i, side, k, level, exact);
                    }
                }
            }
        }
        if brep_geometry::env_read::var("BREP_DEBUG_SOLID_SWEEP").is_ok() {
            eprintln!("  band {a:.9}..{b:.9} n {n} worst {worst:.3e} at {worst_at:?}");
        }
        if n >= n_cap && worst > 1e-6 * engine.scale {
            return Err(refuse(
                "fit_tolerance",
                format!(
                    "a boundary piece of the band {a}..{b} stays {worst:.3e} off its envelope at {n} samples \
                     (interval {}, {}, sample {}, level {}, o {})",
                    worst_at.0,
                    if worst_at.1 == 0 { "lo" } else { "hi" },
                    worst_at.2,
                    worst_at.3,
                    worst_at.4
                ),
            ));
        }
        if worst <= 1e-8 * engine.scale || n >= n_cap {
            let mut pieces = Vec::new();
            for i in 0..count {
                for values in [&lo[i], &hi[i]] {
                    pieces.push(Piece {
                        points: (0..=n).map(|k| (level_at(sigma[k]), values[k])).collect(),
                        sigma: sigma.clone(),
                        level_segment: false,
                    });
                }
            }
            let bottoms = (0..count).map(|i| (lo[i][0], hi[i][0])).collect();
            let tops = (0..count).map(|i| (lo[i][n], hi[i][n])).collect();
            return Ok((pieces, bottoms, tops));
        }
        n = (n * 2).min(n_cap);
    }
}

/// Chord-length parameters for interpolating `points`, normalised to [0, 1].
/// Not the sampling's own `σ`: the levels cluster at both ends of a band, which
/// near a tip is what keeps a √ end smooth, but at a regular end it makes the
/// curve's speed vanish there, and an interpolant through a zero-speed end
/// cusps (the screw groove's wall folded where it met the closing arc).
fn chord_parameters(points: &[Vec3]) -> Vec<f64> {
    let mut parameters = vec![0.0; points.len()];
    for k in 1..points.len() {
        parameters[k] = parameters[k - 1] + points[k].sub(points[k - 1]).length();
    }
    let total = parameters[points.len() - 1].max(1e-300);
    for parameter in &mut parameters {
        *parameter /= total;
    }
    let last = points.len() - 1;
    parameters[last] = 1.0;
    parameters
}

fn fit_piece(points: &[Vec3]) -> Result<NurbsCurve, KernelRefusal> {
    interpolate_curve(points, 3, &chord_parameters(points)).or_refuse(KernelStage::Fragment, "piece_fit")
}

/// A boundary piece in few spans: the least-squares quintic through its exact
/// samples `points` (`reduced`, the same in reduced coordinates), its ends
/// held, in the fewest spans whose curve stands within the larger of
/// `LEAN_FIT_TOLERANCE` of the scale and the cubic `fit_piece`'s own worst
/// miss of the exact envelope at every mid-point between samples (the points
/// `sample_band` judges the cubic at, here every one): never further from the
/// envelope than the cubic it replaces. Else that cubic. The knots sit at the
/// chord parameters of evenly spaced samples (which gather where the samples
/// do, by the piece's ends, its critical levels), with a ramp of them by each
/// end, where it turns fastest.
fn lean_fit_piece(engine: &Engine, reduced: &[(f64, f64)], points: &[Vec3]) -> Result<NurbsCurve, KernelRefusal> {
    const DEGREE: usize = 5;
    let last = points.len() - 1;
    let parameters = chord_parameters(points);
    let cubic = fit_piece(points)?;
    // The exact envelope between each two samples, at the mid-point of their
    // σ (the levels run a + (b − a)(1 − cos πσ)/2 along a band's piece).
    let (a, b) = (reduced[0].0, reduced[last].0);
    if (b - a).abs() <= 1e-12 * engine.scale {
        return Ok(cubic);
    }
    let sigma = |level: f64| (1.0 - 2.0 * (level - a) / (b - a)).clamp(-1.0, 1.0).acos() / PI;
    let mut truths = Vec::with_capacity(last);
    for k in 0..last {
        let s = 0.5 * (sigma(reduced[k].0) + sigma(reduced[k + 1].0));
        let level = a + (b - a) * (1.0 - (PI * s).cos()) / 2.0;
        let guess = 0.5 * (reduced[k].1 + reduced[k + 1].1);
        let exact = engine
            .intervals_at(level)?
            .iter()
            .flat_map(|x| [x.lo, x.hi])
            .map(|o| guess + engine.o_difference(o, guess))
            .min_by(|x, y| (x - guess).abs().total_cmp(&(y - guess).abs()));
        let Some(exact) = exact else { return Ok(cubic) };
        truths.push(reduced_to_plane(engine, level, exact));
    }
    let miss = |curve: &NurbsCurve| -> Result<f64, KernelRefusal> {
        let mut worst = 0.0f64;
        for (k, truth) in truths.iter().enumerate() {
            let bracket = (parameters[k.saturating_sub(1)], parameters[(k + 2).min(last)]);
            worst = worst.max(distance_in_bracket(curve, *truth, bracket.0, bracket.1)?);
        }
        Ok(worst)
    };
    let tolerance = (LEAN_FIT_TOLERANCE * engine.scale).max(miss(&cubic)?);
    let debug = brep_geometry::env_read::var("BREP_DEBUG_SOLID_SWEEP").is_ok();
    for even in [4usize, 6, 8, 12, 16, 24, 32, 48, 64] {
        let mut at: Vec<usize> = (1..even).map(|k| (k * last + even / 2) / even).collect();
        for ramp in [1usize, 2, 4] {
            if 4 * ramp < last {
                at.extend([ramp, last - ramp]);
            }
        }
        at.sort_unstable();
        at.dedup();
        let spans = at.len() + 1;
        let count = spans + DEGREE;
        if 3 * count > 2 * points.len() {
            break;
        }
        let mut knots = vec![0.0; DEGREE + 1];
        knots.extend(at.iter().map(|&k| parameters[k]));
        knots.extend([1.0; DEGREE + 1]);
        if (DEGREE..DEGREE + spans).any(|k| knots[k + 1] <= knots[k]) {
            continue;
        }
        let Some(controls) = least_squares_controls(points, &parameters, &knots, DEGREE, count) else { continue };
        let Ok(curve) = NurbsCurve::new(DEGREE, knots, controls.iter().map(|p| crate::Vec4::from_point(*p, 1.0)).collect()) else {
            continue;
        };
        let worst = miss(&curve)?;
        if debug {
            eprintln!("  lean fit {} samples {spans} spans: worst mid-point {worst:.3e} (tolerance {tolerance:.3e})", points.len());
        }
        if worst <= tolerance {
            return Ok(curve);
        }
    }
    Ok(cubic)
}

/// The B-spline basis of `degree` on `knots` at `t`: (first index, values).
fn bspline_basis(knots: &[f64], degree: usize, count: usize, t: f64) -> (usize, Vec<f64>) {
    let mut span = degree;
    while span + 1 < count && knots[span + 1] <= t {
        span += 1;
    }
    let mut values = vec![0.0; degree + 1];
    values[0] = 1.0;
    let (mut left, mut right) = (vec![0.0; degree + 1], vec![0.0; degree + 1]);
    for j in 1..=degree {
        left[j] = t - knots[span + 1 - j];
        right[j] = knots[span + j] - t;
        let mut saved = 0.0;
        for r in 0..j {
            let temp = values[r] / (right[r + 1] + left[j - r]);
            values[r] = saved + right[r + 1] * temp;
            saved = left[j - r] * temp;
        }
        values[j] = saved;
    }
    (span - degree, values)
}

/// Control points of the B-spline on `knots` nearest `points` at `parameters`
/// in least squares, its first and last points held at the first and last
/// sample.
fn least_squares_controls(points: &[Vec3], parameters: &[f64], knots: &[f64], degree: usize, count: usize) -> Option<Vec<Vec3>> {
    let (first, last) = (points[0], points[points.len() - 1]);
    let unknowns = count - 2;
    let mut normal = vec![vec![0.0; unknowns]; unknowns];
    let mut rhs = vec![[0.0; 3]; unknowns];
    for (point, &t) in points.iter().zip(parameters).skip(1).take(points.len() - 2) {
        let (start, values) = bspline_basis(knots, degree, count, t);
        // What the held ends contribute here moves to the right side.
        let mut target = *point;
        for (offset, value) in values.iter().enumerate() {
            let index = start + offset;
            if index == 0 {
                target = target.sub(first.scale(*value));
            } else if index == count - 1 {
                target = target.sub(last.scale(*value));
            }
        }
        for (a, va) in values.iter().enumerate() {
            let row = start + a;
            if row == 0 || row == count - 1 {
                continue;
            }
            for (b, vb) in values.iter().enumerate() {
                let column = start + b;
                if column == 0 || column == count - 1 {
                    continue;
                }
                normal[row - 1][column - 1] += va * vb;
            }
            rhs[row - 1][0] += va * target.x;
            rhs[row - 1][1] += va * target.y;
            rhs[row - 1][2] += va * target.z;
        }
    }
    // Gaussian elimination with partial pivoting (symmetric positive definite, small).
    for column in 0..unknowns {
        let pivot = (column..unknowns).max_by(|a, b| normal[*a][column].abs().total_cmp(&normal[*b][column].abs()))?;
        if normal[pivot][column].abs() < 1e-300 {
            return None;
        }
        normal.swap(column, pivot);
        rhs.swap(column, pivot);
        for row in column + 1..unknowns {
            let factor = normal[row][column] / normal[column][column];
            if factor == 0.0 {
                continue;
            }
            for k in column..unknowns {
                normal[row][k] -= factor * normal[column][k];
            }
            for axis in 0..3 {
                rhs[row][axis] -= factor * rhs[column][axis];
            }
        }
    }
    let mut solved = vec![[0.0; 3]; unknowns];
    for row in (0..unknowns).rev() {
        for axis in 0..3 {
            let mut value = rhs[row][axis];
            for k in row + 1..unknowns {
                value -= normal[row][k] * solved[k][axis];
            }
            solved[row][axis] = value / normal[row][row];
        }
    }
    let mut controls = Vec::with_capacity(count);
    controls.push(first);
    controls.extend(solved.iter().map(|p| Vec3::new(p[0], p[1], p[2])));
    controls.push(last);
    controls.iter().all(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite()).then_some(controls)
}

/// Distance from `target` to `curve` over the parameter bracket [a, b].
fn distance_in_bracket(curve: &NurbsCurve, target: Vec3, a: f64, b: f64) -> Result<f64, KernelRefusal> {
    let distance = |t: f64| -> Result<f64, KernelRefusal> {
        Ok(curve.evaluate(t).or_refuse(KernelStage::Fragment, "piece_eval")?.sub(target).length())
    };
    let ratio = 0.618_033_988_749_894_9;
    let (mut lo, mut hi) = (a, b);
    for _ in 0..80 {
        let c = hi - ratio * (hi - lo);
        let d = lo + ratio * (hi - lo);
        if distance(c)? < distance(d)? {
            hi = d;
        } else {
            lo = c;
        }
    }
    distance(0.5 * (lo + hi))
}

/// `below Δ above` as intervals of `o` (both lists at one level).
fn symmetric_difference(below: &[(f64, f64)], above: &[(f64, f64)], angular: bool, tolerance: f64) -> Vec<(f64, f64)> {
    // Normalise to [base, base + 2π) for angular values, splitting wrapped ones.
    let normalise = |list: &[(f64, f64)]| -> Vec<(f64, f64)> {
        let mut out = Vec::new();
        for &(lo, hi) in list {
            if angular {
                let shift = lo.rem_euclid(TAU) - lo;
                let (lo, hi) = (lo + shift, hi + shift);
                if hi > TAU {
                    out.push((lo, TAU));
                    out.push((0.0, hi - TAU));
                } else {
                    out.push((lo, hi));
                }
            } else {
                out.push((lo, hi));
            }
        }
        out
    };
    let a = normalise(below);
    let b = normalise(above);
    let mut cuts: Vec<f64> = a.iter().chain(&b).flat_map(|&(lo, hi)| [lo, hi]).collect();
    cuts.sort_by(|x, y| x.total_cmp(y));
    cuts.dedup_by(|y, x| (*y - *x).abs() < tolerance);
    let inside = |list: &Vec<(f64, f64)>, x: f64| list.iter().any(|&(lo, hi)| x > lo && x < hi);
    let mut out: Vec<(f64, f64)> = Vec::new();
    for w in cuts.windows(2) {
        let m = 0.5 * (w[0] + w[1]);
        if inside(&a, m) != inside(&b, m) && w[1] - w[0] > tolerance {
            if let Some(last) = out.last_mut() {
                if (last.1 - w[0]).abs() < tolerance {
                    last.1 = w[1];
                    continue;
                }
            }
            out.push((w[0], w[1]));
        }
    }
    if angular && out.len() > 1 {
        let first = out[0];
        let last = *out.last().expect("nonempty");
        if first.0.abs() < tolerance && (last.1 - TAU).abs() < tolerance {
            out.pop();
            out[0] = (last.0 - TAU, first.1);
        }
    }
    out
}

/// A reduced point on the section plane the body is built from.
fn reduced_to_plane(engine: &Engine, level: f64, o: f64) -> Vec3 {
    let clip = engine.clip;
    match engine.class {
        Class::Screw(c) => {
            let z = clip.axial[0];
            let alpha = o + z / c;
            engine.frame.world([level * alpha.cos(), level * alpha.sin(), z])
        }
        Class::Turn => {
            let theta = clip.angle.map(|a| a[0]).unwrap_or(0.0);
            engine.frame.world([level * theta.cos(), level * theta.sin(), o])
        }
        Class::Planar => engine.frame.world([level * o.cos(), level * o.sin(), clip.axial[0]]),
    }
}

/// Join pieces end to end into closed loops (in the section plane).
fn assemble_loops(engine: &Engine, pieces: Vec<Piece>) -> Result<Vec<Vec<Piece>>, KernelRefusal> {
    let tolerance = 1e-6 * engine.scale;
    let ends: Vec<(Vec3, Vec3)> = pieces
        .iter()
        .map(|piece| {
            let first = piece.points[0];
            let last = *piece.points.last().expect("nonempty");
            (reduced_to_plane(engine, first.0, first.1), reduced_to_plane(engine, last.0, last.1))
        })
        .collect();
    let mut used = vec![false; pieces.len()];
    let mut orders: Vec<Vec<(usize, bool)>> = Vec::new();
    for start in 0..pieces.len() {
        if used[start] {
            continue;
        }
        used[start] = true;
        let mut order = vec![(start, false)];
        let origin = ends[start].0;
        let mut cursor = ends[start].1;
        let mut guard = 0;
        while cursor.sub(origin).length() > tolerance {
            guard += 1;
            if guard > pieces.len() {
                return Err(refuse("loop_open", "the section's boundary does not close".into()));
            }
            let mut next = None;
            let mut best = tolerance;
            for k in 0..pieces.len() {
                if used[k] {
                    continue;
                }
                for (reversed, end) in [(false, ends[k].0), (true, ends[k].1)] {
                    let d = end.sub(cursor).length();
                    if d < best {
                        best = d;
                        next = Some((k, reversed));
                    }
                }
            }
            let Some((k, reversed)) = next else {
                return Err(refuse(
                    "loop_open",
                    format!("the section's boundary does not close (a gap at {:?})", cursor),
                ));
            };
            used[k] = true;
            order.push((k, reversed));
            cursor = if reversed { ends[k].0 } else { ends[k].1 };
        }
        orders.push(order);
    }
    if orders.len() > 1 {
        // A loop inside another is a hole; not built here.
        let polygon = |order: &Vec<(usize, bool)>| -> Vec<Vec3> {
            order
                .iter()
                .flat_map(|&(k, _)| pieces[k].points.iter().map(|p| reduced_to_plane(engine, p.0, p.1)))
                .collect()
        };
        let polygons: Vec<Vec<Vec3>> = orders.iter().map(polygon).collect();
        for (i, a) in polygons.iter().enumerate() {
            for (j, b) in polygons.iter().enumerate() {
                if i != j && point_in_polygon(engine, a[0], b) {
                    return Err(refuse("section_hole", "the section has a hole, which is not built here".into()));
                }
            }
        }
    }
    let mut slots: Vec<Option<Piece>> = pieces.into_iter().map(Some).collect();
    Ok(orders
        .into_iter()
        .map(|order| {
            order
                .into_iter()
                .map(|(k, reversed)| {
                    let mut piece = slots[k].take().expect("each piece once");
                    if reversed {
                        piece.points.reverse();
                        piece.sigma = piece.sigma.iter().rev().map(|s| 1.0 - s).collect();
                    }
                    piece
                })
                .collect()
        })
        .collect())
}

pub fn point_in_polygon(engine: &Engine, p: Vec3, polygon: &[Vec3]) -> bool {
    let local = |x: Vec3| -> [f64; 2] {
        let l = engine.frame.local(x);
        match engine.class {
            Class::Turn => [l[0].hypot(l[1]), l[2]],
            _ => [l[0], l[1]],
        }
    };
    let q = local(p);
    let mut inside = false;
    for k in 0..polygon.len() {
        let a = local(polygon[k]);
        let b = local(polygon[(k + 1) % polygon.len()]);
        if (a[1] > q[1]) != (b[1] > q[1]) {
            let x = a[0] + (q[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]);
            if x > q[0] {
                inside = !inside;
            }
        }
    }
    inside
}

/// Fit each piece and build the body for one loop.
fn build_body(engine: &Engine, pieces: &[Piece]) -> Result<BrepSolid, KernelRefusal> {
    let clip = engine.clip;
    let mut profile: Vec<NurbsCurve> = Vec::new();
    // Snap shared ends so consecutive curves meet exactly.
    let count = pieces.len();
    let mut start_points: Vec<Vec3> = pieces
        .iter()
        .map(|p| reduced_to_plane(engine, p.points[0].0, p.points[0].1))
        .collect();
    // A level segment is built exactly from its own ends, so the piece after
    // it starts where it ends.
    for (index, piece) in pieces.iter().enumerate() {
        if piece.level_segment && engine.class != Class::Turn {
            let (level, o1) = *piece.points.last().expect("nonempty");
            start_points[(index + 1) % count] = reduced_to_plane(engine, level, o1);
        }
    }
    for (index, piece) in pieces.iter().enumerate() {
        let start = start_points[index];
        let end = start_points[(index + 1) % count];
        if piece.level_segment {
            let (level, o0) = piece.points[0];
            let o1 = piece.points.last().expect("nonempty").1;
            let curve = match engine.class {
                Class::Turn => make_line(start, end),
                Class::Screw(c) => {
                    let shift = clip.axial[0] / c;
                    level_arc(engine, level, o0 + shift, o1 + shift)
                }
                Class::Planar => level_arc(engine, level, o0, o1),
            }
            .or_refuse(KernelStage::Fragment, "level_segment")?;
            profile.push(curve);
            continue;
        }
        let mut points: Vec<Vec3> = piece
            .points
            .iter()
            .map(|p| reduced_to_plane(engine, p.0, p.1))
            .collect();
        points[0] = start;
        let last = points.len() - 1;
        points[last] = end;
        profile.push(if lean_walls_on() && matches!(engine.class, Class::Screw(_)) {
            lean_fit_piece(engine, &piece.points, &points)?
        } else {
            fit_piece(&points)?
        });
    }
    match engine.class {
        Class::Screw(c) => {
            let span = (clip.axial[1] - clip.axial[0]) / c; // radians of screw
            // Over a crest the walls are re-carried below to high order, so 12 a turn is enough.
            // A bar's walls are carried to high order too: a cubic through 64
            // sections a turn stands r·h⁴/384 off the screw (1e-6 at a groove's
            // floor), the quintic through 48 below 1e-9.
            let carried = engine.crest_gap || engine.bar.is_some() || screw_carry_on();
            let per_turn = if engine.crest_gap {
                12.0
            } else if carried && lean_walls_on() {
                LEAN_CARRY_PER_TURN
            } else if carried {
                48.0
            } else {
                64.0
            };
            // Every turn is the screw image of the first: build one and stack
            // copies, so no surface or edge runs the thread's whole length.
            let rows = if carried && thread_rows_on() { (span.abs() / TAU / TURNS_PER_ROW).round().max(1.0) as usize } else { 1 };
            let span = span / rows as f64;
            let sections = ((span.abs() / TAU * per_turn).ceil() as usize).max(8) + 1;
            let mut lofted = Vec::with_capacity(sections);
            for k in 0..sections {
                let angle = span * k as f64 / (sections - 1) as f64;
                let lift = engine.frame.ez.scale(c * angle);
                let moved: Vec<NurbsCurve> = profile
                    .iter()
                    .map(|curve| transform_curve(curve, |x| rotate(x, clip.axis_origin, engine.frame.ez, angle).add(lift)))
                    .collect::<Result<_, _>>()?;
                lofted.push(moved);
            }
            // Carried, every level is the section turned (its pieces disjoint,
            // the engine's intervals), so the loft's self-intersection scan finds
            // nothing the carry keeps (`BREP_SWEEP_SCREW_LOFT_UNSCANNED`, on unless =0).
            let mut body = if carried && screw_loft_unscanned_on() && section_is_simple(&profile, engine.frame.ez, engine.scale) {
                crate::loft_topology::loft_profile_brep_unscanned(&lofted)?
            } else {
                loft_profile_brep(&lofted)?
            };
            if carried {
                carry_along_screw(&mut body, &ScrewAxis::of(engine), c, span, sections - 1)?;
            }
            if rows > 1 {
                body = stack_screw_rows(&body, &ScrewAxis::of(engine), c, span, sections - 1, rows)?;
            }
            Ok(body)
        }
        Class::Turn => {
            let angle = clip.angle.map(|a| a[1] - a[0]).unwrap_or(TAU);
            revolve_profile_brep_seamed(&profile, clip.axis_origin, engine.frame.ez, angle)
                .or_refuse(KernelStage::Fragment, "revolve")
        }
        Class::Planar => extrude_profile_brep(&profile, engine.frame.ez, clip.axial[1] - clip.axial[0]),
    }
}

fn level_arc(engine: &Engine, level: f64, a0: f64, a1: f64) -> Result<NurbsCurve, String> {
    let centre = engine.frame.world([0.0, 0.0, match engine.class {
        Class::Screw(_) | Class::Planar => engine.clip.axial[0],
        Class::Turn => 0.0,
    }]);
    let (start, end) = if a1 >= a0 { (a0, a1) } else { (a1, a0) };
    let arc = make_arc(centre, engine.frame.ex, engine.frame.ey, level, start, end)?;
    if a1 >= a0 {
        Ok(arc)
    } else {
        arc.reversed()
    }
}

fn transform_curve(curve: &NurbsCurve, map: impl Fn(Vec3) -> Vec3) -> Result<NurbsCurve, KernelRefusal> {
    let control_points = curve
        .control_points
        .iter()
        .map(|p| {
            let w = p.w;
            let x = map(Vec3::new(p.x / w, p.y / w, p.z / w));
            crate::Vec4 { x: x.x * w, y: x.y * w, z: x.z * w, w }
        })
        .collect();
    NurbsCurve::new(curve.degree, curve.knots.clone(), control_points).or_refuse(KernelStage::Fragment, "curve_new")
}

/// Refuse a screw or turn whose first or last position reaches the clip.
fn check_ends_clear(engine: &Engine) -> Result<(), KernelRefusal> {
    let clip = engine.clip;
    // Tool boundary samples at its own place (clip frame).
    let mut samples: Vec<[f64; 3]> = Vec::new();
    for (index, source) in engine.sources.iter().enumerate() {
        if let Some(grid) = &engine.grids[index] {
            for i in 0..grid.nu {
                for j in 0..grid.nv {
                    let (u, v) = Engine::grid_param(grid, i, j);
                    samples.push(engine.frame.local(engine.source_point(*source, u, v)));
                }
            }
        }
    }
    let margin = 1e-6 * engine.scale;
    for t in [engine.motion.from, engine.motion.to] {
        for p in &samples {
            let x = engine.frame.local(engine.motion_apply(t, engine.frame.world(*p)));
            let level = x[0].hypot(x[1]);
            if level > clip.radius[1] + margin || level < clip.radius[0] - margin {
                continue;
            }
            if x[2] < clip.axial[0] - margin || x[2] > clip.axial[1] + margin {
                continue;
            }
            if let Some([a0, a1]) = clip.angle {
                let angle = x[1].atan2(x[0]);
                let mid = 0.5 * (a0 + a1);
                let rel = wrap_pi(angle - mid);
                if rel.abs() > 0.5 * (a1 - a0) + 1e-9 {
                    continue;
                }
            }
            return Err(refuse(
                "ends_reach_clip",
                format!(
                    "the tool reaches the clip region at the motion's {} (t = {t}); the sweep is \
                     not invariant there, so the region would be wrong",
                    if t == engine.motion.from { "start" } else { "end" }
                ),
            ));
        }
    }
    Ok(())
}



/// `body` within `clip`'s region (its wedge between its radii and heights),
/// for comparing two answers on what the caller keeps of them.
fn clip_region(body: &BrepSolid, clip: &SweepClip) -> Option<BrepSolid> {
    let ez = clip.axis_direction.normalized().ok()?;
    let ex = clip.reference.sub(ez.scale(clip.reference.dot(ez))).normalized().ok()?;
    let ey = ez.cross(ex);
    let wedge = clip.angle?;
    let ex_w = ex.scale(wedge[0].cos()).add(ey.scale(wedge[0].sin()));
    let at = |rho: f64, z: f64| clip.axis_origin.add(ez.scale(z)).add(ex_w.scale(rho));
    let ([r0, r1], [z0, z1]) = (clip.radius, clip.axial);
    let corners = [at(r0, z0), at(r1, z0), at(r1, z1), at(r0, z1)];
    let profile: Vec<NurbsCurve> = (0..4).map(|k| crate::make_line(corners[k], corners[(k + 1) % 4]).ok()).collect::<Option<_>>()?;
    let region = crate::revolve_profile_brep_seamed(&profile, clip.axis_origin, ez, wedge[1] - wedge[0]).ok()?;
    crate::boolean_operation(body, &region, crate::BooleanOperation::Intersect, &crate::BooleanOptions::default()).ok()
}

