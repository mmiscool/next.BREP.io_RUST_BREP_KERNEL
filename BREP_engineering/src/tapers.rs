//! Conical taper calculations and standard machine taper dimensions.
//!
//! Sample dimensions and rates reference Machinery's Handbook, 27th ed., pp. 926–928.

use crate::{finite, nonnegative, positive, MM_PER_INCH};

/// Diametral taper per unit length, expressed as a dimensionless ratio.
pub fn diametral_taper(
    large_diameter_mm: f64,
    small_diameter_mm: f64,
    length_mm: f64,
) -> Option<f64> {
    if !positive(large_diameter_mm)
        || !nonnegative(small_diameter_mm)
        || small_diameter_mm > large_diameter_mm
        || !positive(length_mm)
    {
        return None;
    }
    finite((large_diameter_mm - small_diameter_mm) / length_mm)
}

/// Angle from the axis to a tapered side, from the diametral taper ratio.
pub fn half_angle_degrees(taper_per_length: f64) -> Option<f64> {
    if !nonnegative(taper_per_length) {
        return None;
    }
    Some((taper_per_length / 2.0).atan().to_degrees())
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MorseTaper {
    /// Change in diameter per unit of axial travel.
    pub diametral_taper: f64,
    /// Large diameter at the socket end.
    pub socket_end_diameter_mm: f64,
    /// Diameter at the small end of the reference plug.
    pub plug_small_end_diameter_mm: f64,
}

/// Morse standard taper numbers MT0–MT7. The taper rate is derived from the
/// basic inch-per-foot value to avoid rounding it twice.
pub fn morse_taper(number: u8) -> Option<MorseTaper> {
    // Taper per foot, large diameter at the socket, small diameter on the plug.
    const MORSE: [(f64, f64, f64); 8] = [
        (0.62460, 0.3561, 0.252),
        (0.59858, 0.475, 0.369),
        (0.59941, 0.700, 0.572),
        (0.60235, 0.938, 0.778),
        (0.62326, 1.231, 1.020),
        (0.63151, 1.748, 1.475),
        (0.62565, 2.494, 2.116),
        (0.62400, 3.270, 2.750),
    ];
    let &(rate_per_foot, socket_in, plug_in) = MORSE.get(usize::from(number))?;
    Some(MorseTaper {
        diametral_taper: rate_per_foot / 12.0,
        socket_end_diameter_mm: socket_in * MM_PER_INCH,
        plug_small_end_diameter_mm: plug_in * MM_PER_INCH,
    })
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct JarnoTaper {
    pub large_diameter_mm: f64,
    pub small_diameter_mm: f64,
    pub taper_length_mm: f64,
}

/// Jarno taper dimensions. The nominal diametral taper is 1:20.
pub fn jarno_taper(number: u8) -> Option<JarnoTaper> {
    if !(2..=20).contains(&number) {
        return None;
    }
    let number = f64::from(number);
    Some(JarnoTaper {
        large_diameter_mm: number / 8.0 * MM_PER_INCH,
        small_diameter_mm: number / 10.0 * MM_PER_INCH,
        taper_length_mm: number / 2.0 * MM_PER_INCH,
    })
}
