//! Centroidal section properties and linear-elastic beam and shaft calculations.
//!
//! Lengths are millimetres, forces newtons, moments N·mm, and moduli and
//! stresses MPa. Beam formulas use small-deflection Euler–Bernoulli theory.

use crate::{finite, nonnegative, positive};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct SectionProperties {
    pub area_mm2: f64,
    /// Centroidal second moment about the horizontal axis.
    pub ix_mm4: f64,
    /// Centroidal second moment about the vertical axis.
    pub iy_mm4: f64,
    pub zx_mm3: f64,
    pub zy_mm3: f64,
}

fn symmetric_section(
    area_mm2: f64,
    ix_mm4: f64,
    iy_mm4: f64,
    width_mm: f64,
    height_mm: f64,
) -> Option<SectionProperties> {
    let zx_mm3 = ix_mm4 / (height_mm / 2.0);
    let zy_mm3 = iy_mm4 / (width_mm / 2.0);
    [area_mm2, ix_mm4, iy_mm4, zx_mm3, zy_mm3]
        .into_iter()
        .all(positive)
        .then_some(SectionProperties {
            area_mm2,
            ix_mm4,
            iy_mm4,
            zx_mm3,
            zy_mm3,
        })
}

/// Solid rectangular section.
pub fn rectangular_section(width_mm: f64, height_mm: f64) -> Option<SectionProperties> {
    if !positive(width_mm) || !positive(height_mm) {
        return None;
    }
    symmetric_section(
        width_mm * height_mm,
        width_mm * height_mm.powi(3) / 12.0,
        height_mm * width_mm.powi(3) / 12.0,
        width_mm,
        height_mm,
    )
}

/// Centred rectangular hollow section with uniform walls and sharp corners.
pub fn rectangular_tube_section(
    width_mm: f64,
    height_mm: f64,
    wall_mm: f64,
) -> Option<SectionProperties> {
    if !positive(wall_mm) {
        return None;
    }
    let outer = rectangular_section(width_mm, height_mm)?;
    let inner = rectangular_section(width_mm - 2.0 * wall_mm, height_mm - 2.0 * wall_mm)?;
    symmetric_section(
        outer.area_mm2 - inner.area_mm2,
        outer.ix_mm4 - inner.ix_mm4,
        outer.iy_mm4 - inner.iy_mm4,
        width_mm,
        height_mm,
    )
}

/// Solid circular section when `inner_diameter_mm` is zero, otherwise an annulus.
pub fn circular_section(
    outer_diameter_mm: f64,
    inner_diameter_mm: f64,
) -> Option<SectionProperties> {
    if !positive(outer_diameter_mm)
        || !nonnegative(inner_diameter_mm)
        || inner_diameter_mm >= outer_diameter_mm
    {
        return None;
    }
    let delta_square =
        (outer_diameter_mm - inner_diameter_mm) * (outer_diameter_mm + inner_diameter_mm);
    let area = PI / 4.0 * delta_square;
    let inertia =
        PI / 64.0 * delta_square * (outer_diameter_mm.powi(2) + inner_diameter_mm.powi(2));
    symmetric_section(area, inertia, inertia, outer_diameter_mm, outer_diameter_mm)
}

/// Doubly symmetric I-section, with equal rectangular flanges and a centred web.
pub fn i_section(
    width_mm: f64,
    height_mm: f64,
    flange_mm: f64,
    web_mm: f64,
) -> Option<SectionProperties> {
    if !positive(web_mm) || web_mm >= width_mm {
        return None;
    }
    let flange = rectangular_section(width_mm, flange_mm)?;
    let web = rectangular_section(web_mm, height_mm - 2.0 * flange_mm)?;
    let flange_offset = (height_mm - flange_mm) / 2.0;
    symmetric_section(
        2.0 * flange.area_mm2 + web.area_mm2,
        2.0 * (flange.ix_mm4 + flange.area_mm2 * flange_offset.powi(2)) + web.ix_mm4,
        2.0 * flange.iy_mm4 + web.iy_mm4,
        width_mm,
        height_mm,
    )
}

/// Distance from the centroidal axis with the same second moment for a concentrated area.
pub fn radius_of_gyration_mm(area_mm2: f64, inertia_mm4: f64) -> Option<f64> {
    if !positive(area_mm2) || !positive(inertia_mm4) {
        return None;
    }
    finite((inertia_mm4 / area_mm2).sqrt())
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BeamLoad {
    SimplySupportedCenterPoint { force_n: f64 },
    SimplySupportedUniform { load_n_per_mm: f64 },
    CantileverTipPoint { force_n: f64 },
    CantileverUniform { load_n_per_mm: f64 },
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeamResponse {
    /// Peak bending moment magnitude.
    pub peak_moment_n_mm: f64,
    /// Peak transverse deflection magnitude.
    pub peak_deflection_mm: f64,
}

/// Peak moment and deflection for a constant-section beam with an ideal support.
pub fn beam_response(
    length_mm: f64,
    elastic_modulus_mpa: f64,
    inertia_mm4: f64,
    load: BeamLoad,
) -> Option<BeamResponse> {
    if ![length_mm, elastic_modulus_mpa, inertia_mm4]
        .into_iter()
        .all(positive)
    {
        return None;
    }
    let length = length_mm;
    let (force, moment_factor, deflection_factor) = match load {
        BeamLoad::SimplySupportedCenterPoint { force_n } => (force_n, 0.25, 1.0 / 48.0),
        BeamLoad::SimplySupportedUniform { load_n_per_mm } => {
            (load_n_per_mm * length, 0.125, 5.0 / 384.0)
        }
        BeamLoad::CantileverTipPoint { force_n } => (force_n, 1.0, 1.0 / 3.0),
        BeamLoad::CantileverUniform { load_n_per_mm } => (load_n_per_mm * length, 0.5, 0.125),
    };
    if !nonnegative(force) {
        return None;
    }
    let peak_moment_n_mm = finite(moment_factor * force * length)?;
    let peak_deflection_mm =
        finite(deflection_factor * force * length.powi(3) / elastic_modulus_mpa / inertia_mm4)?;
    Some(BeamResponse {
        peak_moment_n_mm,
        peak_deflection_mm,
    })
}

/// Extreme-fibre bending stress. The result carries the sign of the moment.
pub fn bending_stress_mpa(moment_n_mm: f64, modulus_mm3: f64) -> Option<f64> {
    if !positive(modulus_mm3) {
        return None;
    }
    finite(moment_n_mm / modulus_mm3)
}

/// Elastic shear stress at the outer radius of a solid or hollow circular shaft.
/// The result carries the sign of the torque.
pub fn circular_shaft_shear_mpa(
    torque_n_mm: f64,
    outer_diameter_mm: f64,
    inner_diameter_mm: f64,
) -> Option<f64> {
    let section = circular_section(outer_diameter_mm, inner_diameter_mm)?;
    finite(torque_n_mm * (outer_diameter_mm / 2.0) / (section.ix_mm4 + section.iy_mm4))
}
