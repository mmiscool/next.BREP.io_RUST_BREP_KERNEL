//! Nominal DIN 6885-1 high-form parallel keys and keyways.

use crate::positive;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ParallelKeySize {
    pub width_mm: f64,
    pub height_mm: f64,
    /// Radial keyway depth measured in from the shaft diameter.
    pub shaft_depth_mm: f64,
    /// Radial keyway depth measured out from the hub bore diameter.
    pub hub_depth_mm: f64,
    /// Inclusive upper shaft diameter for this size.
    pub shaft_through_mm: f64,
}

const fn key(
    shaft_through_mm: f64,
    width_mm: f64,
    height_mm: f64,
    shaft_depth_mm: f64,
    hub_depth_mm: f64,
) -> ParallelKeySize {
    ParallelKeySize {
        width_mm,
        height_mm,
        shaft_depth_mm,
        hub_depth_mm,
        shaft_through_mm,
    }
}

/// 20 cross-sections for shaft diameters over 6 mm through 230 mm.
/// The sizes and nominal groove depths follow DIN 6885-1.
pub const PARALLEL_KEYS: &[ParallelKeySize] = &[
    key(8.0, 2.0, 2.0, 1.2, 1.0),
    key(10.0, 3.0, 3.0, 1.8, 1.4),
    key(12.0, 4.0, 4.0, 2.5, 1.8),
    key(17.0, 5.0, 5.0, 3.0, 2.3),
    key(22.0, 6.0, 6.0, 3.5, 2.8),
    key(30.0, 8.0, 7.0, 4.0, 3.3),
    key(38.0, 10.0, 8.0, 5.0, 3.3),
    key(44.0, 12.0, 8.0, 5.0, 3.3),
    key(50.0, 14.0, 9.0, 5.5, 3.8),
    key(58.0, 16.0, 10.0, 6.0, 4.3),
    key(65.0, 18.0, 11.0, 7.0, 4.4),
    key(75.0, 20.0, 12.0, 7.5, 4.9),
    key(85.0, 22.0, 14.0, 9.0, 5.4),
    key(95.0, 25.0, 14.0, 9.0, 5.4),
    key(110.0, 28.0, 16.0, 10.0, 6.4),
    key(130.0, 32.0, 18.0, 11.0, 7.4),
    key(150.0, 36.0, 20.0, 12.0, 8.4),
    key(170.0, 40.0, 22.0, 13.0, 9.4),
    key(200.0, 45.0, 25.0, 15.0, 10.4),
    key(230.0, 50.0, 28.0, 17.0, 11.4),
];

/// Select a key for the nominal shaft diameter. A diameter on a shared boundary
/// uses the smaller key.
pub fn parallel_key_for_shaft(diameter_mm: f64) -> Option<&'static ParallelKeySize> {
    if !positive(diameter_mm) || diameter_mm <= 6.0 {
        return None;
    }
    PARALLEL_KEYS
        .iter()
        .find(|size| diameter_mm <= size.shaft_through_mm)
}
