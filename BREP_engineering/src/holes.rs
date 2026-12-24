//! Nominal fastener clearance-hole diameters from ISO 273:1979.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ClearanceSeries {
    Fine,
    Medium,
    Coarse,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MetricClearance {
    pub designation: &'static str,
    pub fastener_diameter_mm: f64,
    pub fine_mm: f64,
    pub medium_mm: f64,
    pub coarse_mm: f64,
}

impl MetricClearance {
    pub const fn diameter_mm(self, series: ClearanceSeries) -> f64 {
        match series {
            ClearanceSeries::Fine => self.fine_mm,
            ClearanceSeries::Medium => self.medium_mm,
            ClearanceSeries::Coarse => self.coarse_mm,
        }
    }
}

const fn size(
    designation: &'static str,
    fastener_diameter_mm: f64,
    fine_mm: f64,
    medium_mm: f64,
    coarse_mm: f64,
) -> MetricClearance {
    MetricClearance {
        designation,
        fastener_diameter_mm,
        fine_mm,
        medium_mm,
        coarse_mm,
    }
}

/// Selected sizes from M1.6 to M24. M12, M14, and M16 use ISO 273 diameters.
/// See Alstom DTRF 150210 N, table 1, and Tohnichi Technical Data, table 8-7.
pub const METRIC_CLEARANCE_SIZES: &[MetricClearance] = &[
    size("M1.6", 1.6, 1.7, 1.8, 2.0),
    size("M2", 2.0, 2.2, 2.4, 2.6),
    size("M2.5", 2.5, 2.7, 2.9, 3.1),
    size("M3", 3.0, 3.2, 3.4, 3.6),
    size("M3.5", 3.5, 3.7, 3.9, 4.2),
    size("M4", 4.0, 4.3, 4.5, 4.8),
    size("M5", 5.0, 5.3, 5.5, 5.8),
    size("M6", 6.0, 6.4, 6.6, 7.0),
    size("M7", 7.0, 7.4, 7.6, 8.0),
    size("M8", 8.0, 8.4, 9.0, 10.0),
    size("M10", 10.0, 10.5, 11.0, 12.0),
    size("M12", 12.0, 13.0, 13.5, 14.5),
    size("M14", 14.0, 15.0, 15.5, 16.5),
    size("M16", 16.0, 17.0, 17.5, 18.5),
    size("M18", 18.0, 19.0, 20.0, 21.0),
    size("M20", 20.0, 21.0, 22.0, 24.0),
    size("M22", 22.0, 23.0, 24.0, 26.0),
    size("M24", 24.0, 25.0, 26.0, 28.0),
];

pub fn metric_clearance(designation: &str) -> Option<&'static MetricClearance> {
    METRIC_CLEARANCE_SIZES
        .iter()
        .find(|size| size.designation.eq_ignore_ascii_case(designation.trim()))
}
