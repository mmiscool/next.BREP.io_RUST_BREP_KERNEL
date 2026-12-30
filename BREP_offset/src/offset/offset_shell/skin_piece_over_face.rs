//! A piece of an offset carrier joins its face's skin only over that face.
//!
//! Where the seed cannot choose among a face's offset pieces, every piece
//! whose test point reads the offset distance from its own trimmed face is
//! taken for the skin, within the skin band. The band is a length that does
//! not shrink with the wall (2e-3 at least, a quarter of the wall at most),
//! and it is spent on a distance: a point past the face's rim by a length l,
//! over a wall d, is only l²/2d farther from the face than d. So on a thin
//! wall a strip of the carrier well past the rim reads within the band.
//!
//! Cause: a tray a fifth of a unit wide and many long, its edges rounded,
//! shelled to a wall of half the round (0.0143). The strip of an inner wall's
//! carrier between the wall's tangent rim and the floor, its test point 0.0037
//! past the rim, read 4.65e-4 over the distance against a band of 2e-3, was
//! kept, and came back as a fin inside the material: the volume right, the
//! area 5e-4 over. Eight of ten such trays tried did so.
//!
//! The band is read here as the length it is: a piece is over its face when
//! its test point stands no farther past the face's rim than the band, which
//! is a departure of sqrt(d² + band²) − d. A hundredth of the band is always
//! allowed, for a fitted carrier's own error.

use crate::BrepSolid;

/// `BREP_SHELL_SKIN_PIECE_OVER_FACE`: a carrier piece joins every-piece skin
/// only where it stands over its own face (off by default).
fn switched_on() -> bool {
    crate::switch!("BREP_SHELL_SKIN_PIECE_OVER_FACE", true)
}

/// The share of the band a fitted carrier's own error may always take.
const FIT: f64 = 1e-2;

/// Whether a piece whose test point `departure` from the offset `distance`
/// of its own face, already within `band` of it, is over that face. `source`
/// is the body shelled, read only to report a declined piece in its resolution.
pub(super) fn over_face(source: &BrepSolid, departure: f64, distance: f64, band: f64) -> bool {
    let over = !switched_on() || within(departure, distance, band);
    if !over && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        let r = brep_topology::Resolution::of(&[source]).map_or(f64::NAN, |resolution| resolution.r);
        eprintln!(
            "skin piece past its face: departure {departure:.3e} ({:.1} r), band {band:.3e} ({:.1} r), wall {:.3e}, r {r:.3e}",
            departure / r, band / r, distance.abs()
        );
    }
    over
}

/// Whether `departure` is what a point within `band` of the rim reads.
fn within(departure: f64, distance: f64, band: f64) -> bool {
    let wall = distance.abs();
    let reach = ((wall * wall + band * band).sqrt() - wall).max(FIT * band);
    departure.is_finite() && wall.is_finite() && band.is_finite() && departure.abs() <= reach
}

