//! Number, letter and fractional inch drill sizes.

use crate::{positive, MM_PER_INCH};
use std::fmt;

// Nominal diameters in inches, Machinery's Handbook, 27th ed., p. 2525.
const NUMBER_INCHES: [f64; 97] = [
    0.2280, 0.2210, 0.2130, 0.2090, 0.2055, 0.2040, 0.2010, 0.1990, 0.1960, 0.1935, 0.1910, 0.1890,
    0.1850, 0.1820, 0.1800, 0.1770, 0.1730, 0.1695, 0.1660, 0.1610, 0.1590, 0.1570, 0.1540, 0.1520,
    0.1495, 0.1470, 0.1440, 0.1405, 0.1360, 0.1285, 0.1200, 0.1160, 0.1130, 0.1110, 0.1100, 0.1065,
    0.1040, 0.1015, 0.0995, 0.0980, 0.0960, 0.0935, 0.0890, 0.0860, 0.0820, 0.0810, 0.0785, 0.0760,
    0.0730, 0.0700, 0.0670, 0.0635, 0.0595, 0.0550, 0.0520, 0.0465, 0.0430, 0.0420, 0.0410, 0.0400,
    0.0390, 0.0380, 0.0370, 0.0360, 0.0350, 0.0330, 0.0320, 0.0310, 0.0292, 0.0280, 0.0260, 0.0250,
    0.0240, 0.0225, 0.0210, 0.0200, 0.0180, 0.0160, 0.0145, 0.0135, 0.0130, 0.0125, 0.0120, 0.0115,
    0.0110, 0.0105, 0.0100, 0.0095, 0.0091, 0.0087, 0.0083, 0.0079, 0.0075, 0.0071, 0.0067, 0.0063,
    0.0059,
];

// Nominal diameters in inches, Machinery's Handbook, 27th ed., p. 2525.
const LETTER_INCHES: [f64; 26] = [
    0.234, 0.238, 0.242, 0.246, 0.250, 0.257, 0.261, 0.266, 0.272, 0.277, 0.281, 0.290, 0.295,
    0.302, 0.316, 0.323, 0.332, 0.339, 0.348, 0.358, 0.368, 0.377, 0.386, 0.397, 0.404, 0.413,
];

/// An inch drill designation. Fractional sizes are indexed in 1/64 inch increments.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum InchDrill {
    Number(u8),
    Letter(char),
    SixtyFourths(u8),
}

impl InchDrill {
    /// Nominal size for #1–#97, A–Z, or 1/64–1 inch. Letters are case-insensitive.
    pub fn diameter_in(self) -> Option<f64> {
        match self {
            Self::Number(number) => NUMBER_INCHES
                .get(usize::from(number.checked_sub(1)?))
                .copied(),
            Self::Letter(letter) if letter.is_ascii_alphabetic() => LETTER_INCHES
                .get(letter.to_ascii_uppercase() as usize - 'A' as usize)
                .copied(),
            Self::SixtyFourths(numerator) if (1..=64).contains(&numerator) => {
                Some(f64::from(numerator) / 64.0)
            }
            _ => None,
        }
    }

    pub fn diameter_mm(self) -> Option<f64> {
        Some(self.diameter_in()? * MM_PER_INCH)
    }
}

impl fmt::Display for InchDrill {
    fn fmt(&self, out: &mut fmt::Formatter<'_>) -> fmt::Result {
        match *self {
            Self::Number(number) => write!(out, "#{number}"),
            Self::Letter(letter) => write!(out, "{}", letter.to_ascii_uppercase()),
            Self::SixtyFourths(count) => {
                let divisor = 1u8 << count.trailing_zeros().min(6);
                let numerator = count / divisor;
                let denominator = 64 / divisor;
                if denominator == 1 {
                    write!(out, "{numerator}\"")
                } else {
                    write!(out, "{numerator}/{denominator}\"")
                }
            }
        }
    }
}

/// Iterate over the 187 nominal designations. Different designations can have the same diameter.
pub fn inch_drills() -> impl Iterator<Item = InchDrill> {
    (1..=97)
        .map(InchDrill::Number)
        .chain(('A'..='Z').map(InchDrill::Letter))
        .chain((1..=64).map(InchDrill::SixtyFourths))
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DrillMatch {
    Nearest,
    AtMost,
    AtLeast,
}

/// Select from the inch catalog using a millimetre target. An equal-distance tie
/// chooses the smaller diameter. Equal diameters follow catalog order.
pub fn match_inch_drill(target_mm: f64, selection: DrillMatch) -> Option<InchDrill> {
    if !positive(target_mm) {
        return None;
    }
    inch_drills()
        .filter_map(|drill| Some((drill, drill.diameter_mm()?)))
        .filter(|&(_, diameter)| match selection {
            DrillMatch::Nearest => true,
            DrillMatch::AtMost => diameter <= target_mm,
            DrillMatch::AtLeast => diameter >= target_mm,
        })
        .min_by(|a, b| {
            (a.1 - target_mm)
                .abs()
                .total_cmp(&(b.1 - target_mm).abs())
                .then(a.1.total_cmp(&b.1))
        })
        .map(|(drill, _)| drill)
}

/// Axial height of a conical drill point at the given included angle.
pub fn drill_point_height_mm(diameter_mm: f64, included_angle_degrees: f64) -> Option<f64> {
    if !positive(diameter_mm) || !(0.0 < included_angle_degrees && included_angle_degrees < 180.0) {
        return None;
    }
    crate::finite(diameter_mm / 2.0 / (included_angle_degrees.to_radians() / 2.0).tan())
}
