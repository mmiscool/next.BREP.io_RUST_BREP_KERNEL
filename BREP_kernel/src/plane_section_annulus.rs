//! Measure the oblique section of a certified finite annulus as the
//! difference of two circular strips, clipped by the two axial ends.

use crate::{AnalyticSurface, BrepSolid, FaceRecord, Vec3, Vec4};
use brep_geometry::analytic_surface::{recognize_circle, RecognizedCircle};
use std::f64::consts::TAU;

struct Ring {
    id: u64,
    circle: RecognizedCircle,
    turn: f64,
}

struct Cap {
    normal: Vec3,
    rings: [Ring; 2],
}

fn read_cap(solid: &BrepSolid, face: &FaceRecord, band: f64) -> Option<Cap> {
    let AnalyticSurface::Plane { origin, u_dir, v_dir, .. } = face.surface.analytic()? else {
        return None;
    };
    let [first, second] = face.loops.as_slice() else { return None };
    let mut normal = u_dir.cross(*v_dir).normalized().ok()?;
    if !face.same_sense {
        normal = normal.scale(-1.0);
    }
    let ring = |region: &crate::LoopRecord| -> Option<Ring> {
        let [use_] = region.coedges.as_slice() else { return None };
        let edge = solid.edges.iter().find(|edge| edge.id == use_.edge_id)?;
        let curve = &edge.curve;
        let trim = &use_.pcurve;
        if curve.degree != 2 || trim.degree != 2 || trim.knots.len() != curve.knots.len()
            || trim.control_points.len() != curve.control_points.len()
            || curve.domain().ok()? != [edge.t0, edge.t1]
        {
            return None;
        }
        let knot_band = 64.0 * f64::EPSILON * edge.t0.abs().max(edge.t1.abs()).max(1.0);
        if trim.knots.iter().enumerate().any(|(index, knot)| {
            let reference = if use_.forward {
                curve.knots[index]
            } else {
                edge.t0 + (edge.t1 - curve.knots[curve.knots.len() - 1 - index])
            };
            (knot - reference).abs() > knot_band
        }) {
            return None;
        }
        // On an affine carrier the lifted trim has the same control weights.
        // Compare its entire net in the coedge's direction.
        let count = curve.control_points.len();
        for (index, control) in trim.control_points.iter().enumerate() {
            let reference = curve.control_points[if use_.forward { index } else { count - 1 - index }];
            let p = control.point().ok()?;
            let lift = origin.add(u_dir.scale(p.x)).add(v_dir.scale(p.y));
            if !(control.w > 0.0 && reference.w > 0.0)
                || (control.w - reference.w).abs() > 64.0 * f64::EPSILON * reference.w
                || lift.sub(reference.point().ok()?).length() > band
            {
                return None;
            }
        }
        let circle = recognize_circle(curve, edge.t0, edge.t1, band)?;
        let angle = super::level::circle_angle(curve, &circle, normal, band)?;
        if (angle.abs() - TAU).abs() > 1e-10 || circle.axis.cross(normal).length() > 1e-10 {
            return None;
        }
        let turn = if use_.forward { angle } else { -angle };
        Some(Ring { id: edge.id, circle, turn })
    };
    let mut rings = [ring(first)?, ring(second)?];
    rings.sort_by(|a, b| a.circle.radius.total_cmp(&b.circle.radius));
    let [inner, outer] = &rings;
    if inner.circle.centre.sub(outer.circle.centre).length() > band
        || inner.turn >= 0.0 || outer.turn <= 0.0
    {
        return None;
    }
    Some(Cap { normal, rings })
}

fn bounded_wall(
    face: &FaceRecord,
    lower: &Ring,
    upper: &Ring,
    axis: Vec3,
    outward: bool,
    band: f64,
) -> Option<()> {
    let AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. } = face.surface.analytic()? else {
        return None;
    };
    if (rho0 - lower.circle.radius).abs() > band || (rho1 - lower.circle.radius).abs() > band
        || frame.axis.cross(axis).length() > 1e-10
        || frame.origin.sub(lower.circle.centre).cross(axis).length() > band
    {
        return None;
    }
    let [region] = face.loops.as_slice() else { return None };
    if region.coedges.len() != 4 {
        return None;
    }
    let chart = &face.surface;
    let [u0, u1] = chart.domain_u().ok()?;
    let [v_min, v_max] = chart.domain_v().ok()?;
    let u = 0.5 * (u0 + u1);
    let param_band = 1e-10;
    let near = |a: f64, b: f64| (a - b).abs() <= param_band;
    let spans = |a: f64, b: f64, from: f64, to: f64| {
        near(a.min(b), from.min(to)) && near(a.max(b), from.max(to))
    };
    let coordinates = |coedge: &crate::CoedgeRecord| {
        coedge.pcurve.control_points.iter().map(|point| {
            (point.w > 0.0).then(|| point.point().ok()).flatten()
        }).collect::<Option<Vec<_>>>()
    };
    let level = |ring: &Ring| -> Option<f64> {
        let coedge = region.coedges.iter().find(|coedge| coedge.edge_id == ring.id)?;
        let points = coordinates(coedge)?;
        let first = points.first()?;
        let last = points.last()?;
        let v = first.y;
        let increasing = last.x >= first.x;
        if v < v_min - param_band || v > v_max + param_band
            || !spans(first.x, last.x, u0, u1)
            || points.iter().any(|point| !near(point.y, v))
            || points.windows(2).any(|pair| {
                let step = pair[1].x - pair[0].x;
                if increasing { step < -param_band } else { step > param_band }
            })
            || chart.evaluate(u, v).ok()?.sub(ring.circle.centre).dot(axis).abs() > band
        {
            return None;
        }
        Some(v)
    };
    let (v0, v1) = (level(lower)?, level(upper)?);
    let seams: Vec<_> = region.coedges.iter().filter(|coedge| ![lower.id, upper.id].contains(&coedge.edge_id)).collect();
    let [s0, s1] = seams.as_slice() else { return None };
    if s0.edge_id != s1.edge_id || s0.forward == s1.forward {
        return None;
    }
    let seam_u = |coedge: &crate::CoedgeRecord| -> Option<f64> {
        let points = coordinates(coedge)?;
        let [a, b] = points.as_slice() else { return None };
        (coedge.pcurve.degree == 1 && near(a.x, b.x) && spans(a.y, b.y, v0, v1)).then_some(a.x)
    };
    if near(v0, v1) || !spans(seam_u(s0)?, seam_u(s1)?, u0, u1) {
        return None;
    }
    let v = 0.5 * (v0 + v1);
    let delta = chart.evaluate(u, v).ok()?.sub(frame.origin);
    let radial = delta.sub(axis.scale(delta.dot(axis))).normalized().ok()?;
    let surface_normal = chart.normal(u, v).ok()?;
    let same_sense = if face.same_sense == outward { 1.0 } else { -1.0 };
    (surface_normal.dot(radial) * same_sense >= 1.0 - 1e-9).then_some(())
}

struct Annulus {
    origin: Vec3,
    axis: Vec3,
    height: f64,
    inner: f64,
    outer: f64,
}

impl Annulus {
    fn read(solid: &BrepSolid, band: f64) -> Option<Self> {
        let [shell] = solid.shells.as_slice() else { return None };
        if !solid.kind.is_solid() || solid.genus != 1 || shell.faces.len() != 4
            || solid.vertices.len() != 4 || solid.edges.len() != 6
            || solid.edges.iter().any(|edge| edge.degenerate)
        {
            return None;
        }
        let (caps, walls): (Vec<_>, Vec<_>) = shell.faces.iter().partition(|face| face.surface.is_affine().unwrap_or(false));
        let ([a, b], [first, second]) = (caps.as_slice(), walls.as_slice()) else { return None };
        let (lower, upper) = (read_cap(solid, a, band)?, read_cap(solid, b, band)?);
        let origin = lower.rings[0].circle.centre;
        let span = upper.rings[0].circle.centre.sub(origin);
        let height = span.length();
        let axis = span.normalized().ok()?;
        let inner = lower.rings[0].circle.radius;
        let outer = lower.rings[1].circle.radius;
        let gap = outer - inner;
        if !(height > 64.0 * band && gap > 64.0 * band && gap <= 1e-4 * inner)
            || lower.normal.cross(axis).length() > 1e-10 || upper.normal.cross(axis).length() > 1e-10
            || lower.normal.dot(axis) >= 0.0 || upper.normal.dot(axis) <= 0.0
            || (upper.rings[0].circle.radius - inner).abs() > band
            || (upper.rings[1].circle.radius - outer).abs() > band
        {
            return None;
        }
        let bounded = |face, index: usize| {
            bounded_wall(face, &lower.rings[index], &upper.rings[index], axis, index == 1, band)
        };
        bounded(first, 0).and_then(|()| bounded(second, 1))
            .or_else(|| bounded(second, 0).and_then(|()| bounded(first, 1)))?;
        solid.validate().is_empty().then_some(Self { origin, axis, height, inner, outer })
    }
}

fn disc_strip(radius: f64, low: f64, high: f64) -> f64 {
    let integral = |x: f64| {
        let q = (x / radius).clamp(-1.0, 1.0);
        radius * radius * (q.asin() + q * ((1.0 - q) * (1.0 + q)).sqrt())
    };
    integral(high) - integral(low)
}

pub(super) struct Section {
    pub(super) area: f64,
    annulus: Annulus,
    offsets: [f64; 2],
    axial_projection: f64,
    transverse: f64,
}

pub(super) fn section(solid: &BrepSolid, point: Vec3, unit: Vec3) -> Option<Section> {
    let coordinate_scale = solid.vertices.iter().map(|vertex| vertex.point.length()).fold(1.0, f64::max);
    let band = 512.0 * f64::EPSILON * coordinate_scale.max(1.0);
    let annulus = Annulus::read(solid, band)?;
    let along = annulus.axis.dot(unit);
    let transverse = annulus.axis.cross(unit).length();
    if transverse <= 64.0 * f64::EPSILON || along == 0.0 {
        return None;
    }
    let d = point.sub(annulus.origin).dot(unit);
    let offsets = [d / transverse, (d - along * annulus.height) / transverse];
    let (lo, hi) = (offsets[0].min(offsets[1]), offsets[0].max(offsets[1]));
    let area = (disc_strip(annulus.outer, lo, hi) - disc_strip(annulus.inner, lo, hi)) / along.abs();
    // Four disc primitives are subtracted before dividing by the axial
    // projection; near a vanishing projection their cancellation is unsafe.
    let noise = 128.0 * f64::EPSILON * (annulus.outer * annulus.outer + annulus.inner * annulus.inner) / along.abs();
    let resolution = 1e-10_f64.max(1e-7 * area.abs());
    (area.is_finite() && area > 16.0 * noise && noise <= 0.125 * resolution)
        .then_some(Section { area, annulus, offsets, axial_projection: along.abs(), transverse })
}

impl Section {
    pub(super) fn independent_area(&self) -> Option<f64> {
        let [a, b] = self.offsets;
        let Annulus { inner, outer, .. } = self.annulus;
        // When the axial caps are outside the entire projected outer disc,
        // the section consists of two complete ellipses. Their semiaxes
        // give the area directly, without integrating a chord at tangency.
        if a.min(b) <= -outer && a.max(b) >= outer {
            return Some(std::f64::consts::PI * (outer - inner) * (outer + inner) / self.axial_projection);
        }
        // Independently integrate two disc chord lengths along the finite
        // axis. Each column stores a constant radius and affine line offset.
        let tolerance = 1e-12_f64.max(1e-9 * self.area);
        let integral = |radius| {
            let columns = [
                Vec4 { x: radius, y: 0.0, z: self.offsets[0], w: 0.0 },
                Vec4 { x: radius, y: 0.0, z: self.offsets[1], w: self.annulus.height },
            ];
            super::level::interval(&columns, self.transverse, tolerance * 0.25, 0)
        };
        let (outer, outer_error) = integral(self.annulus.outer)?;
        let (inner, inner_error) = integral(self.annulus.inner)?;
        (outer_error + inner_error <= tolerance).then_some(outer - inner)
    }
}

