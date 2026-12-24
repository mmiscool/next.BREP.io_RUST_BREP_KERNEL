//! `BREP_MASS_AFFINE_CENTRED` (default off): a planar face's boundary integrals are taken
//! relative to a point of its own trim, not the uv origin.
//!
//! The affine lane reads a plane's area as Green's sum of `x·y' − y·x'` over the trim pcurves
//! and closing chords, and its moments as `∮ G dv` with `G = ∫ g du` anchored at the domain's
//! u start. Both are exact for any origin, but in floating point every term is multiplied by
//! the raw uv coordinates. A plane whose chart is much larger than the face (a split's
//! half-space cap: uv ≈ 7e6, trims 14 long) adds a one-ulp joint gap or a 1e-9 tangent
//! round-off at 7e6 times, and reads the area 8.6e-6 wrong. Off its own trim the integrand is
//! the same polynomial, so the switch only moves where the sums start.
use super::*;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_MASS_AFFINE_CENTRED", false)
}

/// The start of the face's first trim pcurve: the uv point the boundary integrals are taken
/// about. `None` while the switch is off, or when the face has no trim to read it from.
pub(super) fn anchor(face: &FaceRecord) -> Result<Option<Vec3>, String> {
    if !enabled() {
        return Ok(None);
    }
    let Some(first) = face.loops.iter().flat_map(|loop_record| &loop_record.coedges).next() else {
        return Ok(None);
    };
    let [start, _] = first.pcurve.domain()?;
    let point = first.pcurve.evaluate(start)?;
    Ok((point.x.is_finite() && point.y.is_finite()).then_some(point))
}

/// [`integration::closed_parameter_space_area`] about `centre`: the same stations and the same
/// closing chords, each term on coordinates relative to `centre`.
pub(super) fn closed_area(face: &FaceRecord, centre: Vec3) -> Result<f64, String> {
    let mut area = 0.0;
    for loop_record in &face.loops {
        for coedge in &loop_record.coedges {
            for pair in integration::curve_breaks(&coedge.pcurve)?.windows(2) {
                for panel in rule::curve_panels(&coedge.pcurve, pair[0], pair[1])? {
                    for (parameter, weight) in panel.stations() {
                        let (point, tangent) = coedge.pcurve.deriv1(parameter)?;
                        let (x, y) = (point.x - centre.x, point.y - centre.y);
                        area += weight * 0.5 * (x * tangent.y - y * tangent.x);
                    }
                }
            }
        }
    }
    for (end, start) in integration::loop_closing_chords(face)? {
        area += 0.5
            * crate::polygon::area_term(
                [end.x - centre.x, end.y - centre.y],
                [start.x - centre.x, start.y - centre.y],
            );
    }
    Ok(area)
}

