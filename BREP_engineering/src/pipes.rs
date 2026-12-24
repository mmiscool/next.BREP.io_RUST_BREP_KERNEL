//! Nominal dimensions of ASME B36.10 wrought steel pipe.
//!
//! Tables use the inch series. Millimetre results are exact conversions of those
//! nominal dimensions. See Machinery's Handbook, 27th ed., pp. 2526–2529.

use crate::{finite, positive, MM_PER_INCH};
use std::f64::consts::PI;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PipeSchedule {
    Schedule40,
    Schedule80,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PipeDimensions {
    pub outside_diameter_mm: f64,
    pub wall_thickness_mm: f64,
}

impl PipeDimensions {
    pub fn inside_diameter_mm(self) -> f64 {
        self.outside_diameter_mm - 2.0 * self.wall_thickness_mm
    }

    /// Nominal cross-sectional area of metal.
    pub fn metal_area_mm2(self) -> f64 {
        PI * self.wall_thickness_mm * (self.outside_diameter_mm - self.wall_thickness_mm)
    }

    /// Mass per metre of straight pipe for the supplied material density.
    pub fn mass_kg_per_m(self, density_kg_per_m3: f64) -> Option<f64> {
        if !positive(density_kg_per_m3)
            || !positive(self.wall_thickness_mm)
            || !positive(self.inside_diameter_mm())
        {
            return None;
        }
        finite(self.metal_area_mm2() * (density_kg_per_m3 / 1e6))
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct PipeSize {
    pub nps: &'static str,
    pub dn: u16,
    outside_in: f64,
    schedule_40_in: f64,
    schedule_80_in: f64,
}

impl PipeSize {
    pub fn dimensions(self, schedule: PipeSchedule) -> PipeDimensions {
        let wall_in = match schedule {
            PipeSchedule::Schedule40 => self.schedule_40_in,
            PipeSchedule::Schedule80 => self.schedule_80_in,
        };
        PipeDimensions {
            outside_diameter_mm: self.outside_in * MM_PER_INCH,
            wall_thickness_mm: wall_in * MM_PER_INCH,
        }
    }
}

const fn pipe(
    nps: &'static str,
    dn: u16,
    outside_in: f64,
    schedule_40_in: f64,
    schedule_80_in: f64,
) -> PipeSize {
    PipeSize {
        nps,
        dn,
        outside_in,
        schedule_40_in,
        schedule_80_in,
    }
}

/// NPS 1/8 through 12, in schedules 40 and 80.
pub const STEEL_PIPE_SIZES: &[PipeSize] = &[
    pipe("1/8", 6, 0.405, 0.068, 0.095),
    pipe("1/4", 8, 0.540, 0.088, 0.119),
    pipe("3/8", 10, 0.675, 0.091, 0.126),
    pipe("1/2", 15, 0.840, 0.109, 0.147),
    pipe("3/4", 20, 1.050, 0.113, 0.154),
    pipe("1", 25, 1.315, 0.133, 0.179),
    pipe("1-1/4", 32, 1.660, 0.140, 0.191),
    pipe("1-1/2", 40, 1.900, 0.145, 0.200),
    pipe("2", 50, 2.375, 0.154, 0.218),
    pipe("2-1/2", 65, 2.875, 0.203, 0.276),
    pipe("3", 80, 3.500, 0.216, 0.300),
    pipe("3-1/2", 90, 4.000, 0.226, 0.318),
    pipe("4", 100, 4.500, 0.237, 0.337),
    pipe("5", 125, 5.563, 0.258, 0.375),
    pipe("6", 150, 6.625, 0.280, 0.432),
    pipe("8", 200, 8.625, 0.322, 0.500),
    pipe("10", 250, 10.750, 0.365, 0.594),
    pipe("12", 300, 12.750, 0.406, 0.688),
];

/// Look up an NPS designation. Mixed fractions can separate the whole number
/// and fraction with a hyphen or whitespace.
pub fn steel_pipe_by_nps(nps: &str) -> Option<&'static PipeSize> {
    let nps = nps.split_whitespace().collect::<Vec<_>>().join("-");
    STEEL_PIPE_SIZES.iter().find(|size| size.nps == nps)
}

pub fn steel_pipe_by_dn(dn: u16) -> Option<&'static PipeSize> {
    STEEL_PIPE_SIZES.iter().find(|size| size.dn == dn)
}
