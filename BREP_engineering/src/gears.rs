//! Involute gear proportions, pitch conversions, and drive-component catalogs.

use std::f64::consts::PI;

use crate::MM_PER_INCH;

/// Standard full-depth 20° basic rack (ISO 53, type A).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BasicRack {
    pub pressure_angle_degrees: f64,
    /// Addendum as a multiple of module.
    pub addendum: f64,
    /// Dedendum as a multiple of module.
    pub dedendum: f64,
    /// Root fillet radius as a multiple of module.
    pub root_fillet: f64,
}

pub const ISO_53_TYPE_A: BasicRack = BasicRack {
    pressure_angle_degrees: 20.0,
    addendum: 1.0,
    dedendum: 1.25,
    root_fillet: 0.38,
};

/// Convert teeth per inch of reference diameter to module in millimetres.
pub fn module_from_diametral_pitch(teeth_per_inch: f64) -> f64 {
    MM_PER_INCH / teeth_per_inch
}

/// Convert circular pitch to module in the same length unit.
pub fn module_from_circular_pitch(circular_pitch: f64) -> f64 {
    circular_pitch / PI
}

/// Arc length between corresponding points of adjacent teeth on the pitch circle.
pub fn circular_pitch(module: f64) -> f64 {
    PI * module
}

/// Pitch radius in the module's length unit. Use transverse module for helical gears.
pub fn pitch_radius(module: f64, teeth: usize) -> f64 {
    module * teeth as f64 / 2.0
}

/// Involute base radius from reference radius and transverse pressure angle.
pub fn base_radius(pitch_radius: f64, pressure_angle: f64) -> f64 {
    pitch_radius * pressure_angle.cos()
}

/// Transverse pressure angle from normal pressure angle and the cosine of the
/// reference helix angle.
pub fn transverse_pressure_angle(normal_pressure_angle: f64, helix_cosine: f64) -> f64 {
    (normal_pressure_angle.tan() / helix_cosine).atan()
}

/// Chain sizes: (option, pitch, maximum roller diameter, minimum inner width),
/// in mm. ANSI dimensions use ASME B29.1 tables 1M and 3M, with pitch in exact
/// inch increments. B-series dimensions use ISO 606. Sizes 25 and 35 use the
/// bush diameter in place of the roller diameter.
pub const ROLLER_CHAINS: [(&str, f64, f64, f64); 19] = [
    ("ANSI 25", 6.35, 3.30, 3.10),
    ("ANSI 35", 9.525, 5.08, 4.68),
    ("ANSI 40", 12.70, 7.92, 7.85),
    ("ANSI 41", 12.70, 7.77, 6.25),
    ("ANSI 50", 15.875, 10.16, 9.40),
    ("ANSI 60", 19.05, 11.91, 12.58),
    ("ANSI 80", 25.40, 15.88, 15.75),
    ("ANSI 100", 31.75, 19.05, 18.90),
    ("ANSI 120", 38.10, 22.23, 25.23),
    ("ANSI 140", 44.45, 25.40, 25.23),
    ("ANSI 160", 50.80, 28.58, 31.55),
    ("ISO 05B", 8.00, 5.00, 3.00),
    ("ISO 06B", 9.525, 6.35, 5.72),
    ("ISO 08B", 12.70, 8.51, 7.75),
    ("ISO 10B", 15.875, 10.16, 9.65),
    ("ISO 12B", 19.05, 12.07, 11.68),
    ("ISO 16B", 25.40, 15.88, 17.02),
    ("ISO 20B", 31.75, 19.05, 19.56),
    ("ISO 24B", 38.10, 25.40, 25.40),
];

/// ISO 14 sizes: (option, keys, minor d, major D, key width B), mm.
pub const ISO_14_SPLINE_SIZES: [(&str, usize, f64, f64, f64); 35] = [
    ("Light 6x23x26", 6, 23.0, 26.0, 6.0),
    ("Light 6x26x30", 6, 26.0, 30.0, 6.0),
    ("Light 6x28x32", 6, 28.0, 32.0, 7.0),
    ("Light 8x32x36", 8, 32.0, 36.0, 6.0),
    ("Light 8x36x40", 8, 36.0, 40.0, 7.0),
    ("Light 8x42x46", 8, 42.0, 46.0, 8.0),
    ("Light 8x46x50", 8, 46.0, 50.0, 9.0),
    ("Light 8x52x58", 8, 52.0, 58.0, 10.0),
    ("Light 8x56x62", 8, 56.0, 62.0, 10.0),
    ("Light 8x62x68", 8, 62.0, 68.0, 12.0),
    ("Light 10x72x78", 10, 72.0, 78.0, 12.0),
    ("Light 10x82x88", 10, 82.0, 88.0, 12.0),
    ("Light 10x92x98", 10, 92.0, 98.0, 14.0),
    ("Light 10x102x108", 10, 102.0, 108.0, 16.0),
    ("Light 10x112x120", 10, 112.0, 120.0, 18.0),
    ("Medium 6x11x14", 6, 11.0, 14.0, 3.0),
    ("Medium 6x13x16", 6, 13.0, 16.0, 3.5),
    ("Medium 6x16x20", 6, 16.0, 20.0, 4.0),
    ("Medium 6x18x22", 6, 18.0, 22.0, 5.0),
    ("Medium 6x21x25", 6, 21.0, 25.0, 5.0),
    ("Medium 6x23x28", 6, 23.0, 28.0, 6.0),
    ("Medium 6x26x32", 6, 26.0, 32.0, 6.0),
    ("Medium 6x28x34", 6, 28.0, 34.0, 7.0),
    ("Medium 8x32x38", 8, 32.0, 38.0, 6.0),
    ("Medium 8x36x42", 8, 36.0, 42.0, 7.0),
    ("Medium 8x42x48", 8, 42.0, 48.0, 8.0),
    ("Medium 8x46x54", 8, 46.0, 54.0, 9.0),
    ("Medium 8x52x60", 8, 52.0, 60.0, 10.0),
    ("Medium 8x56x65", 8, 56.0, 65.0, 10.0),
    ("Medium 8x62x72", 8, 62.0, 72.0, 12.0),
    ("Medium 10x72x82", 10, 72.0, 82.0, 12.0),
    ("Medium 10x82x92", 10, 82.0, 92.0, 12.0),
    ("Medium 10x92x102", 10, 92.0, 102.0, 14.0),
    ("Medium 10x102x112", 10, 102.0, 112.0, 16.0),
    ("Medium 10x112x125", 10, 112.0, 125.0, 18.0),
];

/// Normal modules in millimetres for DIN 5480 involute splines.
pub const DIN_5480_MODULES: [f64; 16] = [
    0.5, 0.6, 0.75, 0.8, 1.0, 1.25, 1.5, 1.75, 2.0, 2.5, 3.0, 4.0, 5.0, 6.0, 8.0, 10.0,
];

/// Basic rack for a broached DIN 5480 spline, from DIN 5480-1 table 3.
pub const DIN_5480_BROACHING_RACK: BasicRack = BasicRack {
    pressure_angle_degrees: 30.0,
    addendum: 0.45,
    dedendum: 0.55,
    root_fillet: 0.16,
};

/// Nominal shaft profile shift in modules, from the DIN 5480-1 reference
/// diameter. The caller supplies a positive module and checks the allowed shift.
pub fn din_5480_shaft_profile_shift(module: f64, teeth: usize, reference_diameter: f64) -> f64 {
    let rack = DIN_5480_BROACHING_RACK;
    (reference_diameter - module * teeth as f64 - 2.0 * rack.dedendum * module) / (2.0 * module)
}

/// Profiles: (option, pitch p, 2a, bw, hg, side angle each way (deg), rb, rt), mm.
/// MXL..XXH: ISO 5294 table 2. T5 and T10: MISUMI standard tooth profiles,
/// with the nominal pitch-to-outside diameter difference from Wolfer.
pub const TIMING_BELT_PROFILES: [(&str, f64, f64, f64, f64, f64, f64, f64); 9] = [
    ("MXL", 2.032, 0.508, 0.84, 0.69, 20.0, 0.25, 0.13),
    ("XXL", 3.175, 0.508, 0.96, 0.84, 25.0, 0.35, 0.30),
    ("XL", 5.08, 0.508, 1.32, 1.65, 25.0, 0.41, 0.64),
    ("L", 9.525, 0.762, 3.05, 2.67, 20.0, 1.19, 1.17),
    ("H", 12.7, 1.372, 4.19, 3.05, 20.0, 1.60, 1.60),
    ("XH", 22.225, 2.794, 7.9, 7.14, 20.0, 1.98, 2.39),
    ("XXH", 31.75, 3.048, 12.17, 10.31, 20.0, 3.96, 3.18),
    ("T5", 5.0, 0.84, 1.50, 1.8, 25.0, 0.4, 0.6),
    ("T10", 10.0, 1.86, 3.4, 3.2, 25.0, 0.6, 0.8),
];
