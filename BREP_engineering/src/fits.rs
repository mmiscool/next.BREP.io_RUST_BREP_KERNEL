//! ISO 286 standard tolerance grades and selected hole-basis fits.

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum HoleBasisFit {
    H7G6,
    H7H6,
    H7K6,
}

/// Lower and upper deviations from nominal in micrometres.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Deviations {
    pub lower_um: i16,
    pub upper_um: i16,
}

impl Deviations {
    /// Minimum and maximum size in millimetres.
    pub fn limits_mm(self, nominal_mm: f64) -> [f64; 2] {
        [
            nominal_mm + f64::from(self.lower_um) / 1000.0,
            nominal_mm + f64::from(self.upper_um) / 1000.0,
        ]
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct FitDeviations {
    pub hole: Deviations,
    pub shaft: Deviations,
}

impl FitDeviations {
    /// Minimum and maximum diametral clearance in micrometres.
    /// Negative clearance means interference.
    pub fn clearance_um(self) -> [i16; 2] {
        [
            self.hole.lower_um - self.shaft.upper_um,
            self.hole.upper_um - self.shaft.lower_um,
        ]
    }
}

// ISO 286-1 nominal size bands and IT5–IT14 widths in micrometres.
// Reference: Elesa+Ganter, DIN ISO 286 ISO fundamental tolerances, table 10.8.
const SIZE_LIMITS_MM: [f64; 13] = [
    3.0, 6.0, 10.0, 18.0, 30.0, 50.0, 80.0, 120.0, 180.0, 250.0, 315.0, 400.0, 500.0,
];
const WIDTHS_UM: [[u16; SIZE_LIMITS_MM.len()]; 10] = [
    [4, 5, 6, 8, 9, 11, 13, 15, 18, 20, 23, 25, 27], // IT5
    [6, 8, 9, 11, 13, 16, 19, 22, 25, 29, 32, 36, 40],
    [10, 12, 15, 18, 21, 25, 30, 35, 40, 46, 52, 57, 63],
    [14, 18, 22, 27, 33, 39, 46, 54, 63, 72, 81, 89, 97],
    [25, 30, 36, 43, 52, 62, 74, 87, 100, 115, 130, 140, 155],
    [40, 48, 58, 70, 84, 100, 120, 140, 160, 185, 210, 230, 250],
    [60, 75, 90, 110, 130, 160, 190, 220, 250, 290, 320, 360, 400],
    [
        100, 120, 150, 180, 210, 250, 300, 350, 400, 460, 520, 570, 630,
    ],
    [
        140, 180, 220, 270, 330, 390, 460, 540, 630, 720, 810, 890, 970,
    ],
    [
        250, 300, 360, 430, 520, 620, 740, 870, 1000, 1150, 1300, 1400, 1550,
    ], // IT14
];

fn size_band(nominal_mm: f64) -> Option<usize> {
    if !crate::positive(nominal_mm) {
        return None;
    }
    SIZE_LIMITS_MM.iter().position(|&upper| nominal_mm <= upper)
}

/// ISO 286 tolerance widths in micrometres for IT5–IT14 through 500 mm.
/// The grade supplies the width of the zone. The fundamental deviation places it.
/// A boundary size belongs to the smaller diameter band.
pub fn standard_tolerance_um(nominal_mm: f64, grade: u8) -> Option<u16> {
    let band = size_band(nominal_mm)?;
    let row = usize::from(grade.checked_sub(5)?);
    Some(WIDTHS_UM.get(row)?[band])
}

// ISO 286-2 g6 and k6 deviations through 120 mm. Machinery's Handbook,
// 27th ed., pp. 670–673, lists the associated hole-basis fit limits.
const G6_UPPER_UM: [i16; 8] = [-2, -4, -5, -6, -7, -9, -10, -12];
const K6_LOWER_UM: [i16; 8] = [0, 1, 1, 1, 2, 2, 2, 3];

/// Look up hole and shaft deviations for a positive nominal size through 120 mm.
/// A boundary size belongs to the smaller diameter band.
pub fn hole_basis_fit(nominal_mm: f64, fit: HoleBasisFit) -> Option<FitDeviations> {
    let band = size_band(nominal_mm)?;
    let g6 = *G6_UPPER_UM.get(band)?;
    let k6 = K6_LOWER_UM[band];
    let it6 = WIDTHS_UM[1][band] as i16;
    let (lower_um, upper_um) = match fit {
        HoleBasisFit::H7G6 => (g6 - it6, g6),
        HoleBasisFit::H7H6 => (-it6, 0),
        HoleBasisFit::H7K6 => (k6, k6 + it6),
    };
    Some(FitDeviations {
        hole: Deviations {
            lower_um: 0,
            upper_um: WIDTHS_UM[2][band] as i16,
        },
        shaft: Deviations { lower_um, upper_um },
    })
}
