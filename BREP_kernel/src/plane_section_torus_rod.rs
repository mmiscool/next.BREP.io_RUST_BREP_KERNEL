//! The planar area of the thin annular band shared by a coaxial torus and rod.

use crate::{AnalyticSurface, BrepSolid, CoedgeRecord, FaceRecord, Vec3};
use brep_geometry::analytic_surface::RecognizedCircle;
use brep_topology::mass_properties::{GAUSS_W, GAUSS_X};

struct Band {
    center: Vec3,
    axis: Vec3,
    major: f64,
    minor: f64,
    radius: f64,
    limit: f64,
    tolerance: f64,
}

fn covers(a: f64, b: f64, low: f64, high: f64, tolerance: f64) -> bool {
    (a.min(b) - low).abs() <= tolerance && (a.max(b) - high).abs() <= tolerance
}

fn trim_controls(coedge: &CoedgeRecord) -> Option<Vec<Vec3>> {
    coedge.pcurve.control_points.iter().map(|control| {
        (control.w > 0.0).then(|| control.point().ok()).flatten()
    }).collect()
}

/// Read one full periodic strip with two constant-level loops joined at a
/// single seam. Positive trim weights keep each boundary within its net.
fn periodic_levels(face: &FaceRecord, rings: [u64; 2]) -> Option<[f64; 2]> {
    let [region] = face.loops.as_slice() else { return None };
    let [u0, u1] = face.surface.domain_u().ok()?;
    let [v0, v1] = face.surface.domain_v().ok()?;
    let tolerance = 8192.0 * f64::EPSILON * (u1 - u0).max(v1 - v0).max(1.0);
    let level = |id| {
        let mut uses = region.coedges.iter().filter(|coedge| coedge.edge_id == id);
        let points = trim_controls(uses.next()?)?;
        if uses.next().is_some() {
            return None;
        }
        let first = *points.first()?;
        let last = *points.last()?;
        let direction = (last.x - first.x).signum();
        if first.y < v0 || first.y > v1
            || !covers(first.x, last.x, u0, u1, tolerance)
            || points.iter().any(|p| (p.y - first.y).abs() > tolerance)
            || points.windows(2).any(|pair| direction * (pair[1].x - pair[0].x) < 0.0)
        {
            return None;
        }
        Some(first.y)
    };
    let lower = level(rings[0])?;
    let upper = level(rings[1])?;
    let mut seams = region.coedges.iter().filter(|coedge| !rings.contains(&coedge.edge_id));
    let a = seams.next()?;
    let b = seams.next()?;
    if seams.next().is_some() || a.edge_id != b.edge_id || a.forward == b.forward
        || a.pcurve.degree != 1 || b.pcurve.degree != 1 || (upper - lower).abs() <= tolerance
    {
        return None;
    }
    let seam = |coedge: &CoedgeRecord| {
        let points = trim_controls(coedge)?;
        let [first, last] = points.as_slice() else { return None };
        (covers(first.y, last.y, lower.min(upper), lower.max(upper), tolerance)
            && (first.x - last.x).abs() <= tolerance).then_some(first.x)
    };
    covers(seam(a)?, seam(b)?, u0, u1, tolerance).then_some([lower, upper])
}

impl Band {
    fn radius_height(&self, point: Vec3) -> (f64, f64) {
        let delta = point.sub(self.center);
        (self.axis.cross(delta).length(), self.axis.dot(delta))
    }

    fn wall(&self, face: &FaceRecord, rings: [u64; 2], cylinder: bool) -> Option<()> {
        let [low, high] = periodic_levels(face, rings)?;
        let [u0, u1] = face.surface.domain_u().ok()?;
        let u = 0.5 * (u0 + u1);
        for (v, level) in [(low, -self.limit), (high, self.limit)] {
            let (radius, z) = self.radius_height(face.surface.evaluate(u, v).ok()?);
            if (radius - self.radius).abs() > self.tolerance || (z - level).abs() > self.tolerance {
                return None;
            }
        }
        if !cylinder {
            // The recognized full torus has its inner equator at the middle
            // of the meridian domain. This interval remains on its inner half.
            let [a, b] = face.surface.domain_v().ok()?;
            let quarter = 0.25 * (b - a);
            if !(a + quarter < low.min(high) && low.min(high) < a + 2.0 * quarter
                && a + 2.0 * quarter < low.max(high) && low.max(high) < b - quarter)
            {
                return None;
            }
        }
        let v = 0.5 * (low + high);
        let point = face.surface.evaluate(u, v).ok()?;
        let (radius, height) = self.radius_height(point);
        let expected = if cylinder { self.radius } else { self.major - self.minor };
        let radial = point.sub(self.center).sub(self.axis.scale(height)).normalized().ok()?;
        let normal = face.surface.normal(u, v).ok()?;
        let sign = if face.same_sense == cylinder { 1.0 } else { -1.0 };
        ((radius - expected).abs() <= self.tolerance && height.abs() <= self.tolerance
            && sign * normal.dot(radial) >= 1.0 - 1e-9).then_some(())
    }

    fn read(solid: &BrepSolid) -> Option<Self> {
        let [shell] = solid.shells.as_slice() else { return None };
        let [first, second] = shell.faces.as_slice() else { return None };
        if !solid.kind.is_solid() || solid.genus != 1 || solid.vertices.len() != 2
            || solid.edges.len() != 4 || solid.edges.iter().any(|edge| edge.degenerate)
        {
            return None;
        }
        let (torus, cylinder) = match (first.surface.analytic()?, second.surface.analytic()?) {
            (AnalyticSurface::Torus { .. }, AnalyticSurface::RuledRevolution { .. }) => (first, second),
            (AnalyticSurface::RuledRevolution { .. }, AnalyticSurface::Torus { .. }) => (second, first),
            _ => return None,
        };
        let AnalyticSurface::Torus { frame, major_radius, minor_radius } = torus.surface.analytic()? else {
            return None;
        };
        let AnalyticSurface::RuledRevolution { frame: rod, rho0, rho1, height } = cylinder.surface.analytic()? else {
            return None;
        };
        let center = frame.origin;
        let axis = frame.axis;
        let scale = major_radius.max(center.length()).max(rod.origin.length()).max(height.abs()).max(1.0);
        let tolerance = 8192.0 * f64::EPSILON * scale;
        let equator = major_radius - minor_radius;
        let gap = rho0 - equator;
        if !(equator > 64.0 * tolerance && gap > 64.0 * tolerance && gap < 0.01 * minor_radius)
            || (rho0 - rho1).abs() > tolerance
            || axis.cross(rod.axis).length() > 1e-11
            || axis.cross(rod.origin.sub(center)).length() > tolerance
        {
            return None;
        }
        let limit = (gap * (minor_radius + major_radius - rho0)).sqrt();
        let foot = rod.origin.sub(center).dot(axis);
        let end = foot + height * rod.axis.dot(axis);
        if foot.min(end) >= -limit - tolerance || foot.max(end) <= limit + tolerance {
            return None;
        }
        let band = Self {
            center, axis, major: *major_radius, minor: *minor_radius, radius: *rho0, limit, tolerance,
        };
        let [torus_loop] = torus.loops.as_slice() else { return None };
        let [rod_loop] = cylinder.loops.as_slice() else { return None };
        let mut shared = solid.edges.iter().filter(|edge| {
            torus_loop.coedges.iter().any(|use_| use_.edge_id == edge.id)
                && rod_loop.coedges.iter().any(|use_| use_.edge_id == edge.id)
        });
        let first = shared.next()?;
        let second = shared.next()?;
        if shared.next().is_some() {
            return None;
        }
        let height = |edge: &brep_topology::topology::EdgeRecord| {
            edge.curve.evaluate(edge.t0).ok().map(|point| band.radius_height(point).1)
        };
        let ordered = if height(first)? < height(second)? { [first, second] } else { [second, first] };
        for (edge, z) in ordered.into_iter().zip([-limit, limit]) {
            if edge.curve.degree != 2 || edge.curve.domain().ok()? != [edge.t0, edge.t1] {
                return None;
            }
            if !edge.curve.control_points.iter().all(|control| {
                control.w > 0.0 && control.point().is_ok_and(|point| {
                    (band.radius_height(point).1 - z).abs() <= tolerance
                })
            }) {
                return None;
            }
            let circle = RecognizedCircle {
                centre: center.add(axis.scale(z)), axis, radius: *rho0, worst: 0.0,
            };
            let turn = super::level::circle_angle(&edge.curve, &circle, axis, tolerance)?;
            if (turn.abs() - std::f64::consts::TAU).abs() > 1e-10 {
                return None;
            }
        }
        let rings = ordered.map(|edge| edge.id);
        band.wall(torus, rings, false)?;
        band.wall(cylinder, rings, true)?;
        solid.validate().is_empty().then_some(band)
    }

    fn owner(&self, face: &FaceRecord) -> Option<bool> {
        let coaxial = |origin: Vec3, axis: Vec3| {
            self.axis.cross(axis).length() <= 1e-11
                && self.axis.cross(origin.sub(self.center)).length() <= self.tolerance
        };
        match face.surface.analytic()? {
            AnalyticSurface::Torus { frame, major_radius, minor_radius }
                if coaxial(frame.origin, frame.axis)
                    && frame.origin.sub(self.center).length() <= self.tolerance
                    && (major_radius - self.major).abs() <= self.tolerance
                    && (minor_radius - self.minor).abs() <= self.tolerance => Some(false),
            AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. }
                if coaxial(frame.origin, frame.axis)
                    && (rho0 - self.radius).abs() <= self.tolerance
                    && (rho1 - self.radius).abs() <= self.tolerance => Some(true),
            _ => None,
        }
    }
}

pub(super) struct Section {
    band: Band,
    transverse: f64,
    slope: f64,
    offset: f64,
    pub(super) area: f64,
}

fn gauss(function: impl Fn(f64) -> f64, start: f64, end: f64) -> f64 {
    let half = 0.5 * (end - start);
    let mid = 0.5 * (start + end);
    half * GAUSS_X.iter().zip(GAUSS_W).map(|(x, weight)| weight * function(mid + half * x)).sum::<f64>()
}

impl Section {
    fn offset_at(&self, level: f64) -> f64 {
        (self.offset - level * self.slope) / self.transverse
    }

    fn chord_width(&self, level: f64) -> f64 {
        let band = &self.band;
        let tube = ((band.minor - level) * (band.minor + level)).sqrt();
        let gap = ((band.limit - level) * (band.limit + level)) / (tube + band.major - band.radius);
        let inner = band.radius - gap;
        let x = self.offset_at(level).abs();
        let outer_chord = ((band.radius - x) * (band.radius + x)).sqrt();
        let inner_chord = ((inner - x) * (inner + x)).sqrt();
        2.0 * gap * (band.radius + inner) / (outer_chord + inner_chord) / self.transverse
    }

    pub(super) fn independent_area(&self) -> Option<f64> {
        let band = &self.band;
        let width = |z: f64| {
            let x = self.offset_at(z);
            let inner = band.major - (band.minor * band.minor - z * z).sqrt();
            let chord = |radius: f64| (radius * radius - x * x).sqrt();
            2.0 * (chord(band.radius) - chord(inner)) / self.transverse
        };
        let step = band.limit * 0.125;
        let area = (0..16).map(|i| {
            let low = step * (f64::from(i) - 8.0);
            gauss(width, low, low + step)
        }).sum::<f64>();
        (area.is_finite() && area > 0.0).then_some(area)
    }

    fn cap_lobes(&self, cut: &BrepSolid, caps: &[usize; 2], transverse: Vec3, lateral: Vec3) -> Option<()> {
        let band = &self.band;
        let hits = |side: f64| [-band.limit, band.limit].map(|z| {
            let offset = self.offset_at(z);
            let y = (band.radius * band.radius - offset * offset).sqrt() * side;
            band.center.add(band.axis.scale(z)).add(transverse.scale(offset)).add(lateral.scale(y))
        });
        let faces: Vec<_> = cut.shells.iter().flat_map(|shell| &shell.faces).collect();
        let lobe = |index: usize| {
            let [region] = faces.get(index)?.loops.as_slice() else { return None };
            let [first, second] = region.coedges.as_slice() else { return None };
            let read = |use_: &CoedgeRecord| {
                let mut owners = faces.iter().enumerate().filter(|(other, face)| *other != index
                    && face.loops.iter().flat_map(|region| &region.coedges).any(|coedge| coedge.edge_id == use_.edge_id));
                let cylinder = band.owner(owners.next()?.1)?;
                if owners.next().is_some() {
                    return None;
                }
                let edge = cut.edges.iter().find(|edge| edge.id == use_.edge_id && !edge.degenerate)?;
                let [a, b] = if use_.forward { [edge.t0, edge.t1] } else { [edge.t1, edge.t0] };
                let start = edge.curve.evaluate(a).ok()?;
                let end = edge.curve.evaluate(b).ok()?;
                let midpoint = edge.curve.evaluate(0.5 * (a + b)).ok()?;
                let (radius, height) = band.radius_height(midpoint);
                if height.abs() >= band.limit {
                    return None;
                }
                let expected = if cylinder {
                    band.radius
                } else {
                    band.major - ((band.minor - height) * (band.minor + height)).sqrt()
                };
                let on_plane = self.transverse * midpoint.sub(band.center).dot(transverse) + self.slope * height;
                // The cap rails were fitted. The sampled rail still has to
                // seat on its trimmed carrier and on the requested plane.
                let fit_band = 1e-7 * band.radius.max(1.0);
                if (radius - expected).abs() > fit_band || (on_plane - self.offset).abs() > fit_band {
                    return None;
                }
                let lateral_position = midpoint.sub(band.center).dot(lateral);
                if lateral_position.abs() <= 0.5 * (band.major - band.minor) {
                    return None;
                }
                let side = lateral_position.signum();
                let [low, high] = hits(side);
                let near = |p: Vec3, q: Vec3| p.sub(q).length() <= 2.0 * band.tolerance;
                if !((near(start, low) && near(end, high))
                    || (near(start, high) && near(end, low)))
                {
                    return None;
                }
                Some((cylinder, side, start, end))
            };
            let (wall_a, side_a, start_a, end_a) = read(first)?;
            let (wall_b, side_b, start_b, end_b) = read(second)?;
            (wall_a != wall_b && side_a == side_b && end_a.sub(start_b).length() <= band.tolerance
                && end_b.sub(start_a).length() <= band.tolerance).then_some(side_a)
        };
        (lobe(caps[0])? == -lobe(caps[1])?).then_some(())
    }
}

pub(super) fn section(solid: &BrepSolid, origin: Vec3, normal: Vec3, cut: &BrepSolid, caps: &[usize; 2]) -> Option<Section> {
    let band = Band::read(solid)?;
    let unit = normal.normalized().ok()?;
    let slope = unit.dot(band.axis);
    let transverse_direction = unit.sub(band.axis.scale(slope));
    let transverse = transverse_direction.length();
    let offset = origin.sub(band.center).dot(unit);
    if transverse < 1e-4 {
        return None;
    }
    let level_offset = (offset.abs() + band.limit * slope.abs()) / transverse;
    // Both inner and outer chords exist throughout the band. The lobes are
    // disjoint, and the square-root denominators stay away from grazing.
    if !(level_offset < 0.5 * (band.major - band.minor)) {
        return None;
    }
    let mut section = Section { band, transverse, slope, offset, area: 0.0 };
    let u = transverse_direction.scale(1.0 / transverse);
    section.cap_lobes(cut, caps, u, section.band.axis.cross(u))?;
    let limit = section.band.limit;
    let width = |z| section.chord_width(z);
    let whole = gauss(width, -limit, limit);
    let halves = gauss(width, -limit, 0.0) + gauss(width, 0.0, limit);
    if !halves.is_finite() || halves <= 0.0 || (halves - whole).abs() > 1e-12_f64.max(1e-9 * halves) {
        return None;
    }
    section.area = halves;
    Some(section)
}

