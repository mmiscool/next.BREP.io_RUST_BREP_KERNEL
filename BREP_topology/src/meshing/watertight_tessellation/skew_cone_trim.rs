//! Classify subdivision proposals against the authored trim of a skew cone.

use crate::{AnalyticSurface, FaceRecord, NurbsCurve, Vec3, env_read::Mode};

pub(super) fn mode() -> Mode {
    crate::mode_switch!("BREP_TESS_SKEW_CONE_TRIM", true)
}

/// A conservative trim winding test on a single unwrapped cone chart.
pub(in crate::watertight_tessellation) struct TrimDomain {
    pieces: Vec<TrimPiece>,
}

impl TrimDomain {
    pub(super) fn recognize(face: &FaceRecord) -> Option<Self> {
        match face.surface.analytic()? {
            AnalyticSurface::RuledRevolution { rho0, rho1, .. }
                if (rho0 - rho1).abs() > 1e-9 * rho0.abs().max(rho1.abs()).max(1.0) => {}
            _ => return None,
        }
        let [rim] = face.loops.as_slice() else {
            return None;
        };
        let edges: &[_; 4] = rim.coedges.as_slice().try_into().ok()?;
        let [u0, u1] = face.surface.domain_u().ok()?;
        let [v0, v1] = face.surface.domain_v().ok()?;
        let span = Vec3::new(u1 - u0, v1 - v0, 0.0);
        let pad = 1e-10 * u0.abs().max(u1.abs()).max(v0.abs()).max(v1.abs()).max(1.0);
        let mut endpoints = [[Vec3::default(); 2]; 4];
        let (mut min_u, mut max_u) = (f64::INFINITY, f64::NEG_INFINITY);
        let mut skew = false;
        for (i, edge) in edges.iter().enumerate() {
            let pcurve = &edge.pcurve;
            let [start, end] = pcurve.domain().ok()?;
            if pcurve
                .knots
                .iter()
                .take(pcurve.degree + 1)
                .any(|&k| k != start)
                || pcurve
                    .knots
                    .iter()
                    .rev()
                    .take(pcurve.degree + 1)
                    .any(|&k| k != end)
            {
                return None;
            }
            for control in &pcurve.control_points {
                let p = control.point().ok()?;
                if !(control.w > 0.0 && u0 < p.x && p.x < u1 && v0 < p.y && p.y < v1) {
                    return None;
                }
                min_u = min_u.min(p.x);
                max_u = max_u.max(p.x);
            }
            let first = pcurve.control_points.first()?.point().ok()?;
            let last = pcurve.control_points.last()?.point().ok()?;
            endpoints[i] = [
                Vec3::new(first.x, first.y, 0.0),
                Vec3::new(last.x, last.y, 0.0),
            ];
            skew |= (last.x - first.x).abs() > pad && (last.y - first.y).abs() > pad;
        }
        if !skew || max_u - min_u >= 0.5 * span.x {
            return None;
        }

        // A nondegenerate convex quadrilateral fixes the outer loop's
        // material side in this one chart. Approximate pcurve endpoint joins
        // are closed by the same straight connectors as the trim polygon.
        let winding = endpoints[1][0]
            .sub(endpoints[0][0])
            .cross(endpoints[2][0].sub(endpoints[1][0]))
            .z
            .signum();
        for i in 0..4 {
            let next = (i + 1) % 4;
            let after = (i + 2) % 4;
            let a = endpoints[next][0].sub(endpoints[i][0]);
            let b = endpoints[after][0].sub(endpoints[next][0]);
            let gap = endpoints[next][0].sub(endpoints[i][1]);
            if a.cross(b).z * winding <= pad * pad
                || gap.x.abs() > 1e-7 * span.x
                || gap.y.abs() > 1e-7 * span.y
            {
                return None;
            }
        }
        let mut pieces = Vec::new();
        for (i, edge) in edges.iter().enumerate() {
            TrimPiece::append_curve(&edge.pcurve, pad, 7, &mut pieces)?;
            let ends = [endpoints[i][1], endpoints[(i + 1) % 4][0]];
            pieces.push(TrimPiece::new(&ends, pad)?);
        }
        Some(Self { pieces })
    }

    pub(in crate::watertight_tessellation) fn excludes(&self, [u, v]: [f64; 2]) -> bool {
        if !u.is_finite() || !v.is_finite() {
            return false;
        }
        let query = Vec3::new(u, v, 0.0);
        let mut inside = false;
        for piece in &self.pieces {
            if piece.may_contain(query) {
                return false;
            }
            // Each positive-weight pcurve piece and its end chord lie inside
            // its control hull. A query excluded by the hull's outer bounds
            // sees the same winding before and after replacing it by a chord.
            let [a, b] = piece.ends;
            if (a.y > v) != (b.y > v) {
                let crossing = a.x + (b.x - a.x) * (v - a.y) / (b.y - a.y);
                inside ^= crossing > u;
            }
        }
        !inside
    }
}

pub(super) struct TrimPiece {
    ends: [Vec3; 2],
    bounds: [f64; 4],
    slab: Option<(Vec3, f64, f64)>,
}

impl TrimPiece {
    pub(super) fn new(points: &[Vec3], pad: f64) -> Option<Self> {
        let ends = [*points.first()?, *points.last()?];
        let mut limits = [
            f64::INFINITY,
            f64::NEG_INFINITY,
            f64::INFINITY,
            f64::NEG_INFINITY,
        ];
        for p in points {
            limits[0] = limits[0].min(p.x - pad);
            limits[1] = limits[1].max(p.x + pad);
            limits[2] = limits[2].min(p.y - pad);
            limits[3] = limits[3].max(p.y + pad);
        }
        let delta = ends[1].sub(ends[0]);
        let normal = Vec3::new(-delta.y, delta.x, 0.0).normalized().ok();
        let slab = normal.map(|normal| {
            let mut lo = f64::INFINITY;
            let mut hi = f64::NEG_INFINITY;
            for p in points {
                let height = p.sub(ends[0]).dot(normal);
                lo = lo.min(height - pad);
                hi = hi.max(height + pad);
            }
            (normal, lo, hi)
        });
        Some(Self {
            ends,
            bounds: limits,
            slab,
        })
    }

    pub(super) fn append_curve(
        curve: &NurbsCurve,
        pad: f64,
        depth: u8,
        pieces: &mut Vec<Self>,
    ) -> Option<()> {
        let points: Vec<_> = curve
            .control_points
            .iter()
            .map(|p| p.point().ok())
            .collect::<Option<_>>()?;
        let piece = Self::new(&points, pad)?;
        if depth == 0 || piece.slab.is_some_and(|(_, lo, hi)| hi - lo <= 4.0 * pad) {
            pieces.push(piece);
            return Some(());
        }
        let [a, b] = curve.domain().ok()?;
        let (left, right) = curve.split(a + 0.5 * (b - a)).ok()?;
        Self::append_curve(&left, pad, depth - 1, pieces)?;
        Self::append_curve(&right, pad, depth - 1, pieces)
    }

    fn may_contain(&self, point: Vec3) -> bool {
        let [u0, u1, v0, v1] = self.bounds;
        if point.x < u0 || point.x > u1 || point.y < v0 || point.y > v1 {
            return false;
        }
        self.slab.is_none_or(|(normal, lo, hi)| {
            let h = point.sub(self.ends[0]).dot(normal);
            lo <= h && h <= hi
        })
    }

    pub(super) fn separates(&self, triangle: [Vec3; 3]) -> bool {
        let [u0, u1, v0, v1] = self.bounds;
        if triangle.iter().all(|p| p.x < u0)
            || triangle.iter().all(|p| p.x > u1)
            || triangle.iter().all(|p| p.y < v0)
            || triangle.iter().all(|p| p.y > v1)
        {
            return true;
        }
        self.slab.is_some_and(|(normal, lo, hi)| {
            let h = triangle.map(|p| p.sub(self.ends[0]).dot(normal));
            h.iter().all(|&d| d < lo) || h.iter().all(|&d| d > hi)
        })
    }

    pub(super) fn crosses_ray(&self, point: Vec3) -> bool {
        let [a, b] = self.ends;
        (a.y > point.y) != (b.y > point.y)
            && a.x + (b.x - a.x) * (point.y - a.y) / (b.y - a.y) > point.x
    }
}


