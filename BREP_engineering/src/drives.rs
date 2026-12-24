//! Belt pitch lengths and approximate two-sprocket chain geometry.
//!
//! See Machinery's Handbook, 27th ed., pp. 2388–2389 and 2457.

use crate::{finite, nonnegative, positive};
use std::f64::consts::{PI, TAU};

#[derive(Clone, Copy, Debug, PartialEq)]
pub enum BeltLayout {
    Open,
    Crossed,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct BeltGeometry {
    pub pitch_length_mm: f64,
    pub first_wrap_radians: f64,
    pub second_wrap_radians: f64,
}

/// Tangent geometry of two pulleys joined by a belt. Supply pitch diameters.
/// Wrap angles are returned in input order, including when the pulleys are swapped.
pub fn belt_geometry(
    first_diameter_mm: f64,
    second_diameter_mm: f64,
    centres_mm: f64,
    layout: BeltLayout,
) -> Option<BeltGeometry> {
    if ![first_diameter_mm, second_diameter_mm, centres_mm]
        .into_iter()
        .all(positive)
    {
        return None;
    }
    let first = first_diameter_mm / 2.0;
    let second = second_diameter_mm / 2.0;
    if centres_mm <= first + second {
        return None;
    }
    let (first_wrap_radians, second_wrap_radians, sine) = match layout {
        BeltLayout::Open => {
            let sine = (second - first) / centres_mm;
            let correction = 2.0 * sine.asin();
            (PI - correction, PI + correction, sine)
        }
        BeltLayout::Crossed => {
            let sine = (first + second) / centres_mm;
            let wrap = PI + 2.0 * sine.asin();
            (wrap, wrap, sine)
        }
    };
    let straight = centres_mm * (1.0 - sine * sine).sqrt();
    Some(BeltGeometry {
        pitch_length_mm: finite(
            2.0 * straight + first * first_wrap_radians + second * second_wrap_radians,
        )?,
        first_wrap_radians,
        second_wrap_radians,
    })
}

/// Ideal driven speed from driver RPM and the ratio of tooth counts or pitch diameters.
pub fn driven_rpm(driver_rpm: f64, driver_size: f64, driven_size: f64) -> Option<f64> {
    if !nonnegative(driver_rpm) || !positive(driver_size) || !positive(driven_size) {
        return None;
    }
    finite(driver_rpm * (driver_size / driven_size))
}

fn chain_factors(first_teeth: u32, second_teeth: u32) -> Option<(f64, f64, f64)> {
    if first_teeth < 3 || second_teeth < 3 {
        return None;
    }
    let first = f64::from(first_teeth);
    let second = f64::from(second_teeth);
    let minimum_centres = 0.5 / (PI / first).sin() + 0.5 / (PI / second).sin();
    Some((
        (first + second) / 2.0,
        ((first - second) / TAU).powi(2),
        minimum_centres,
    ))
}

/// Approximate chain length in pitches for a two-sprocket drive, before rounding to links.
/// Express shaft centre distance in pitches. The pitch circles must be disjoint.
pub fn chain_length_pitches(
    first_teeth: u32,
    second_teeth: u32,
    centres_in_pitches: f64,
) -> Option<f64> {
    let (mean_teeth, correction, minimum_centres) = chain_factors(first_teeth, second_teeth)?;
    if !positive(centres_in_pitches) || centres_in_pitches <= minimum_centres {
        return None;
    }
    finite(2.0 * centres_in_pitches + mean_teeth + correction / centres_in_pitches)
}

/// Approximate shaft centre distance in pitches for a specified chain length in pitches.
/// Uses the larger positive root of the chain length formula.
pub fn chain_centres_in_pitches(
    first_teeth: u32,
    second_teeth: u32,
    length_in_pitches: f64,
) -> Option<f64> {
    let (mean_teeth, correction, minimum_centres) = chain_factors(first_teeth, second_teeth)?;
    if !positive(length_in_pitches) || length_in_pitches <= mean_teeth {
        return None;
    }
    let term = (length_in_pitches - mean_teeth) / 4.0;
    let centres = term + (term * term - correction / 2.0).sqrt();
    (positive(centres) && centres > minimum_centres).then_some(centres)
}
