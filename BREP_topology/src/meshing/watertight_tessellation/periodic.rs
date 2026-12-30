use super::*;

mod trim;
mod rim;
use rim::{rotate_rim_to_seam, complete_rim_seam};
mod biperiodic;
mod unrolled;
mod wrap_wavy;
mod band;
mod seam_wall;

use trim::{seam_meridian_samples, unaligned_rim_outline};

pub(super) use band::{close_periodic_band, close_periodic_spiral_annulus};
pub(super) use biperiodic::{close_biperiodic_seam_band, close_biperiodic_straddle_band};
pub use seam_wall::{
    close_periodic_recut_wall, polygon_is_simple, seam_straddle_wall_polygons,
    unwrap_seam_crossing_trim,
};
pub(super) use seam_wall::{closed_gaps, seam_patch_one_point_enabled, unwrap_seam_patch_with_gap};
pub(super) use trim::{close_periodic_trim, pole_loop_split, tessellate_full_biperiodic_face};
pub(super) use unrolled::unrolled_rim_wall;
pub(super) use wrap_wavy::{close_periodic_wavy_band, close_periodic_wrap_wall};
