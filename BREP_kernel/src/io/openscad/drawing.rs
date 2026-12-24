//! The outlines of a 2D drawing `import()` reads (DXF or SVG), in the
//! program's millimetres: lines, circular and elliptical arcs and cubic
//! Béziers end to end, and whole circles and ellipses, each exactly as the
//! file gives it.

use std::f64::consts::TAU;

/// One piece of a drawing's outline.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum DrawingSegment {
    Line { a: [f64; 2], b: [f64; 2] },
    /// A circular arc from `a` to `b` counter-clockwise about `center`.
    Arc { center: [f64; 2], radius: f64, a: [f64; 2], b: [f64; 2] },
    /// A cubic Bézier from `p[0]` to `p[3]` with control points `p[1]`, `p[2]`.
    Cubic { p: [[f64; 2]; 4] },
    /// An elliptical arc: the points `center + u cos t + v sin t` from `a`
    /// to `b` as `t` grows, `u` and `v` conjugate semi-axes (counter-clockwise
    /// when `v` lies counter-clockwise of `u`, else clockwise). Any affine
    /// map takes it to another exactly, the ends kept as given.
    EllipseArc { center: [f64; 2], u: [f64; 2], v: [f64; 2], a: [f64; 2], b: [f64; 2] },
}

impl DrawingSegment {
    pub fn start(&self) -> [f64; 2] {
        match self {
            DrawingSegment::Line { a, .. } | DrawingSegment::Arc { a, .. } | DrawingSegment::EllipseArc { a, .. } => *a,
            DrawingSegment::Cubic { p } => p[0],
        }
    }

    pub fn end(&self) -> [f64; 2] {
        match self {
            DrawingSegment::Line { b, .. } | DrawingSegment::Arc { b, .. } | DrawingSegment::EllipseArc { b, .. } => *b,
            DrawingSegment::Cubic { p } => p[3],
        }
    }

    /// The segment moved point by point by `at`, whose linear part is
    /// `linear`. With `scale`, the map is a move, a turn and an even scale by
    /// it that keeps directions turning the same way, and an arc stays an arc
    /// of its radius times `scale`; with none, an arc becomes the elliptical
    /// arc it is mapped to. A Bézier and an elliptical arc are mapped exactly
    /// by any affine map.
    pub fn moved(self, at: impl Fn([f64; 2]) -> [f64; 2], linear: impl Fn([f64; 2]) -> [f64; 2], scale: Option<f64>) -> Self {
        match self {
            DrawingSegment::Line { a, b } => DrawingSegment::Line { a: at(a), b: at(b) },
            DrawingSegment::Arc { center, radius, a, b } => match scale {
                Some(s) => DrawingSegment::Arc { center: at(center), radius: radius * s, a: at(a), b: at(b) },
                None => DrawingSegment::EllipseArc { center: at(center), u: linear([radius, 0.0]), v: linear([0.0, radius]), a: at(a), b: at(b) },
            },
            DrawingSegment::Cubic { p } => DrawingSegment::Cubic { p: p.map(at) },
            DrawingSegment::EllipseArc { center, u, v, a, b } => DrawingSegment::EllipseArc { center: at(center), u: linear(u), v: linear(v), a: at(a), b: at(b) },
        }
    }

    /// The segment with its ends moved to `a` and `b` (a joint's point).
    pub fn with_ends(self, a: [f64; 2], b: [f64; 2]) -> Self {
        match self {
            DrawingSegment::Line { .. } => DrawingSegment::Line { a, b },
            DrawingSegment::Arc { center, radius, .. } => DrawingSegment::Arc { center, radius, a, b },
            DrawingSegment::Cubic { p } => DrawingSegment::Cubic { p: [a, p[1], p[2], b] },
            DrawingSegment::EllipseArc { center, u, v, .. } => DrawingSegment::EllipseArc { center, u, v, a, b },
        }
    }
}

/// The point at parameter `t` of the ellipse `center + u cos t + v sin t`.
pub(crate) fn ellipse_point(center: [f64; 2], u: [f64; 2], v: [f64; 2], t: f64) -> [f64; 2] {
    let (s, c) = t.sin_cos();
    [center[0] + u[0] * c + v[0] * s, center[1] + u[1] * c + v[1] * s]
}

/// The parameter of a point on (or by) the ellipse `center + u cos t + v sin t`:
/// the angle of its pre-image on the unit circle.
pub(crate) fn ellipse_parameter(center: [f64; 2], u: [f64; 2], v: [f64; 2], p: [f64; 2]) -> f64 {
    let (dx, dy) = (p[0] - center[0], p[1] - center[1]);
    let det = u[0] * v[1] - u[1] * v[0];
    let c = (dx * v[1] - dy * v[0]) / det;
    let s = (u[0] * dy - u[1] * dx) / det;
    s.atan2(c)
}

/// An elliptical arc's start parameter and its sweep in (0, 2π] as the
/// parameter grows from `a` to `b`.
pub(crate) fn ellipse_arc_span(center: [f64; 2], u: [f64; 2], v: [f64; 2], a: [f64; 2], b: [f64; 2]) -> (f64, f64) {
    let t0 = ellipse_parameter(center, u, v, a);
    let sweep = (ellipse_parameter(center, u, v, b) - t0).rem_euclid(TAU);
    (t0, if sweep == 0.0 { TAU } else { sweep })
}

/// The principal semi-axes of the ellipse of conjugate semi-axes `u`, `v`:
/// the major one, then the minor one a quarter turn counter-clockwise of it.
pub(crate) fn principal_axes(u: [f64; 2], v: [f64; 2]) -> ([f64; 2], [f64; 2]) {
    // The eigenvectors of u uᵀ + v vᵀ, the lengths the roots of its eigenvalues.
    let (p, r, q) = (u[0] * u[0] + v[0] * v[0], u[1] * u[1] + v[1] * v[1], u[0] * u[1] + v[0] * v[1]);
    let half = 0.5 * (p + r);
    let spread = (0.5 * (p - r)).hypot(q);
    let (major, minor) = ((half + spread).sqrt(), (half - spread).max(0.0).sqrt());
    let (s, c) = (0.5 * (2.0 * q).atan2(p - r)).sin_cos();
    ([major * c, major * s], [-minor * s, minor * c])
}

/// A closed outline of a drawing.
#[derive(Clone, Debug, PartialEq)]
pub enum DrawingLoop {
    /// Segments end to end, the last ending where the first starts. A
    /// segment may run either way along the loop: an arc keeps its own
    /// counter-clockwise direction.
    Path(Vec<DrawingSegment>),
    Circle { center: [f64; 2], radius: f64 },
    /// Centre and conjugate semi-axes.
    Ellipse { center: [f64; 2], u: [f64; 2], v: [f64; 2] },
}
