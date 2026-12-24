//! Close-coiled helical compression springs made from round wire.
//!
//! Uses the linear-elastic body rate and the Wahl stress correction. The coils
//! are assumed active throughout the applied deflection. See Machinery's
//! Handbook, 27th ed., pp. 320–324.

use crate::{finite, nonnegative, positive};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CompressionSpring {
    rate_n_per_mm: f64,
    mean_coil_diameter_mm: f64,
    wire_diameter_mm: f64,
}

impl CompressionSpring {
    /// Shear modulus is in MPa. A fractional active coil count is accepted.
    pub fn new(
        wire_diameter_mm: f64,
        mean_coil_diameter_mm: f64,
        active_coils: f64,
        shear_modulus_mpa: f64,
    ) -> Option<Self> {
        if ![
            wire_diameter_mm,
            mean_coil_diameter_mm,
            active_coils,
            shear_modulus_mpa,
        ]
        .into_iter()
        .all(positive)
            || mean_coil_diameter_mm <= wire_diameter_mm
        {
            return None;
        }
        let ratio = wire_diameter_mm / mean_coil_diameter_mm;
        let rate_n_per_mm =
            (shear_modulus_mpa / active_coils) * (wire_diameter_mm / 8.0) * ratio.powi(3);
        positive(rate_n_per_mm).then_some(Self {
            rate_n_per_mm,
            mean_coil_diameter_mm,
            wire_diameter_mm,
        })
    }

    pub fn rate_n_per_mm(self) -> f64 {
        self.rate_n_per_mm
    }

    pub fn spring_index(self) -> f64 {
        self.mean_coil_diameter_mm / self.wire_diameter_mm
    }

    pub fn wahl_factor(self) -> f64 {
        let inverse = self.wire_diameter_mm / self.mean_coil_diameter_mm;
        (4.0 - inverse) / (4.0 * (1.0 - inverse)) + 0.615 * inverse
    }

    pub fn deflection_mm(self, load_n: f64) -> Option<f64> {
        if !nonnegative(load_n) {
            return None;
        }
        finite(load_n / self.rate_n_per_mm)
    }

    pub fn load_n(self, deflection_mm: f64) -> Option<f64> {
        if !nonnegative(deflection_mm) {
            return None;
        }
        finite(self.rate_n_per_mm * deflection_mm)
    }

    pub fn shear_stress_mpa(self, load_n: f64) -> Option<f64> {
        if !nonnegative(load_n) {
            return None;
        }
        finite(
            self.wahl_factor() * (8.0 / PI) * load_n * self.mean_coil_diameter_mm
                / self.wire_diameter_mm.powi(3),
        )
    }

    pub fn energy_j(self, deflection_mm: f64) -> Option<f64> {
        finite((deflection_mm / 2000.0) * self.load_n(deflection_mm)?)
    }
}
