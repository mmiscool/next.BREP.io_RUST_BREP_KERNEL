//! Chord certification switch for generic trimmed ring tori.

use crate::env_read::Mode;

pub(super) fn mode() -> Mode {
    crate::mode_switch!("BREP_TESS_CERTIFIED_TRIMMED_TORUS", true)
}
