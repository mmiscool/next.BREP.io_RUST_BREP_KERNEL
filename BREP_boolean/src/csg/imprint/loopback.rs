//! Closed sections and closed boundary edges use the same source resolution.
//! The imprint and assembler run synchronously on the Boolean caller. No
//! resolution reads occur in parallel meshing or sewing.
use crate::{BrepSolid, NurbsCurve, Vec3};
use brep_geometry::spatial::Aabb;
use std::cell::Cell;

/// Enables preservation of resolved closed sections during Boolean operations.
/// The curved-ring revolve admission depends on this protection at assembly.
pub fn enabled() -> bool {
    crate::switch!("BREP_IMPRINT_LOOPBACK_SCALE", true)
}

#[derive(Clone, Copy)]
struct Resolution {
    diagonal: f64,
    r: f64,
}

// Bounded samples only. A fitted or extended carrier's control box can
// exceed the input by orders of magnitude.
fn measure<'a>(solids: impl IntoIterator<Item = &'a BrepSolid>) -> Option<Resolution> {
    let mut bounds = Aabb::empty();
    for solid in solids {
        for v in &solid.vertices {
            bounds.include_point(v.point);
        }
        for e in &solid.edges {
            for i in 0..=16 {
                bounds.include_point(
                    e.curve
                        .evaluate(e.t0 + (e.t1 - e.t0) * i as f64 / 16.)
                        .ok()?,
                );
            }
        }
        for f in solid.shells.iter().flat_map(|s| &s.faces) {
            let mut uv = Aabb::empty();
            for ce in f.loops.iter().flat_map(|l| &l.coedges) {
                let [a, b] = ce.pcurve.domain().ok()?;
                for i in 0..=16 {
                    let q = ce.pcurve.evaluate(a + (b - a) * i as f64 / 16.).ok()?;
                    uv.include_point(Vec3::new(q.x, q.y, 0.));
                }
            }
            if !uv.diagonal().is_finite() {
                continue;
            }
            let [u0, u1] = f.surface.domain_u().ok()?;
            let [v0, v1] = f.surface.domain_v().ok()?;
            let low = uv.minimum;
            let span = uv.maximum.sub(low);
            for i in 0..=4 {
                for j in 0..=4 {
                    let u = (low.x + span.x * i as f64 / 4.).clamp(u0, u1);
                    let v = (low.y + span.y * j as f64 / 4.).clamp(v0, v1);
                    bounds.include_point(f.surface.evaluate(u, v).ok()?);
                }
            }
        }
    }
    let diagonal = bounds.diagonal();
    let magnitude = [bounds.minimum, bounds.maximum]
        .into_iter()
        .flat_map(|q| [q.x, q.y, q.z])
        .map(f64::abs)
        .fold(0., f64::max);
    let r = (1e-7 * diagonal).max(64. * f64::EPSILON * magnitude);
    (r.is_finite() && r > 0.).then_some(Resolution { diagonal, r })
}

thread_local! {static ACTIVE:Cell<Option<Resolution>>=const{Cell::new(None)};}
pub(crate) struct Scope(Option<Resolution>);
impl Drop for Scope {
    fn drop(&mut self) {
        ACTIVE.set(self.0);
    }
}

// Recursive solves inherit the outer source reading, even after a translation.
pub(crate) fn enter<'a>(solids: impl IntoIterator<Item = &'a BrepSolid>) -> Option<Scope> {
    if !enabled() || ACTIVE.get().is_some() {
        return None;
    }
    // Tolerance rule, “The scale”. Measure all original operands together.
    // Only scaled() converts this reading into working units.
    let reading = if crate::switch!("BREP_IMPRINT_SOURCE_RESOLUTION", true) {
        let inputs: Vec<_> = solids.into_iter().collect();
        let source = brep_topology::Resolution::of(&inputs)?;
        if !(source.r.is_finite() && source.r > 0.) {
            return None;
        }
        Resolution { diagonal: source.diagonal, r: source.r }
    } else {
        measure(solids)?
    };
    Some(Scope(ACTIVE.replace(Some(reading))))
}

// Only a change of units adjusts r. The factor is relative to the caller.
pub(crate) fn scaled(factor: f64) -> Option<Scope> {
    if !enabled() {
        return None;
    }
    let source = ACTIVE.get()?;
    Some(Scope(ACTIVE.replace(Some(Resolution {
        r: source.r * factor,
        ..source
    }))))
}

pub(crate) fn working_resolution() -> Option<f64> {
    current().map(|reading| reading.r)
}

fn current() -> Option<Resolution> {
    let reading = ACTIVE.get()?;
    debug_assert!(reading.r.is_finite() && reading.r > 0.);
    Some(reading)
}

pub(super) fn resolved(length: f64, chord: f64, piece: &NurbsCurve, t0: f64, t1: f64) -> bool {
    let Some(source) = current() else {
        return false;
    };
    if length < 4. * chord || chord > source.r {
        return false;
    }
    let Ok(anchor) = piece.evaluate(t0) else {
        return false;
    };
    let keep = [0.25, 0.5, 0.75].into_iter().any(|t| {
        piece
            .evaluate(t0 + (t1 - t0) * t)
            .is_ok_and(|p| p.sub(anchor).length() >= source.r)
    });
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "loopback section keep={keep} length={length:e} D={:e} r={:e}",
            source.diagonal, source.r
        );
    }
    keep
}

pub(crate) fn distinct(distance: f64) -> bool {
    let Some(source) = current() else {
        return false;
    };
    if distance < source.r {
        return false;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "loopback closed edge distance={distance:e} D={:e} r={:e}",
            source.diagonal, source.r
        );
    }
    true
}

/// A constructed, one-edge loop has no other incident edge whose endpoint
/// would need moving. It may use an already sewn seam if no third vertex
/// competes for either anchor. Bound even the interior tests by half the
/// nearest clearance. Leave input edge identities to the ordinary scan.
pub(crate) fn seam_band(
    start: Vec3,
    anchor: Vec3,
    points: impl Iterator<Item = Vec3>,
    weld: f64,
) -> Option<f64> {
    let reading = current()?;
    let gap = start.sub(anchor).length();
    let mut band = reading.r.min(weld);
    if gap > band {
        return None;
    }
    for q in points {
        let d = start.sub(q).length().min(anchor.sub(q).length());
        let rounding = 64. * f64::EPSILON * (reading.diagonal.max(q.length()));
        if d <= rounding {
            continue;
        }
        band = band.min(0.25 * d);
        if gap > band {
            return None;
        }
    }
    Some(band)
}

/// A small, closed cut can disappear when all of its chart samples
/// snap together. Keep its sampling finer than the source resolution,
/// mapped through the two surface derivatives at the cut.
pub(crate) fn chart_band(surface: &crate::NurbsSurface, cut: &NurbsCurve, old: f64) -> Option<f64> {
    let reading = current()?;
    let [a, b] = cut.domain().ok()?;
    let start = cut.evaluate(a).ok()?;
    let end = cut.evaluate(b).ok()?;
    if start.sub(end).length() > old {
        return None;
    }
    let mut speed = 0.0_f64;
    let mut span = 0.0_f64;
    let mut reach = 0.0_f64;
    let anchor = surface.evaluate(start.x, start.y).ok()?;
    for i in 0..8 {
        let q = cut.evaluate(a + (b - a) * (i as f64 / 8.)).ok()?;
        span = span.max(q.sub(start).length());
        if span > old * 8. {
            return None;
        }
        let derivatives = surface.derivatives(q.x, q.y, 1).ok()?;
        reach = reach.max(derivatives[0][0].sub(anchor).length());
        speed = speed
            .max(derivatives[1][0].length())
            .max(derivatives[0][1].length());
    }
    if !(speed > 0. && reach >= reading.r) {
        return None;
    }
    let band = reading.r / (16. * speed);
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!(
            "loopback chart span={span:e} speed={speed:e} r={:e} band={band:e} old={old:e}",
            reading.r
        );
    }
    (band > 0. && band < old).then_some(band)
}

/// A short seam can meet a closed section at each end. Even when the
/// joint residual fits its band, merging the two ends would retract one
/// of the edge splits. Check the groups so a third vertex cannot bridge
/// two separated rings.
pub(super) fn separate_rings(
    pieces: &[super::ImprintPieceRecord],
    a: &[(u64, Vec3)],
    b: &[(u64, Vec3)],
) -> bool {
    let Some(reading) = current() else {
        return false;
    };
    let ring = |id: u64, anchor: Vec3| {
        pieces.iter().any(|piece| {
            piece.start_vertex_id == id
                && piece.end_vertex_id == id
                && piece
                    .curve
                    .evaluate((piece.t0 + piece.t1) * 0.5)
                    .is_ok_and(|p| p.sub(anchor).length() >= reading.r)
        })
    };
    for &(i, p) in a {
        for &(j, q) in b {
            let separation = p.sub(q).length();
            if separation > reading.r && ring(i, p) && ring(j, q) {
                if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
                    eprintln!(
                        "loopback separate rings gap={separation:e} r={:e}",
                        reading.r
                    );
                }
                return true;
            }
        }
    }
    false
}

