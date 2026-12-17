//! Watertight, chord-tolerance-driven BREP tessellation.
//!
//! The classic per-face tessellator samples every face independently, so
//! adjacent faces disagree along their shared edge and the mesh has cracks.
//! Here every EDGE is sampled once — adaptively, until the 3D chord sag is
//! below the chord tolerance — and both adjacent faces consume the exact
//! same sample positions (endpoints come from the shared vertex records), so
//! coincidence along shared edges holds bit-for-bit by construction.  Each
//! face is then triangulated in parameter space: trim loops built from the
//! shared samples (holes bridged to the outer loop), ear clipping, then
//! conforming interior-edge splits until interior chords also meet the
//! tolerance.  Boundary edges are never split, so no T-junctions can appear.

pub use crate::topology::{BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord};
pub use crate::{KnotVector, Mesh, Vec3};
use rustc_hash::FxHashMap;
pub use std::collections::{HashMap, HashSet};



mod profile;
pub mod triangulate;
mod periodic;
mod edge_sampling;
mod display_cylinder;
mod display_cylinder_memo;
pub use display_cylinder::{
    partial_cylinder_display, partial_revolution_display, tessellate_native_viewport,
    tessellate_with_revolution_viewport,
    PartialCylinderDisplay, PartialRevolutionDisplay, ViewportTessellation,
};
pub mod chord_budget;
pub mod chord_audit;
mod spline_chord_audit;
pub use chord_budget::{sample_edge_polyline_checked, EdgeChordError, EdgeChordFailure, TessellationError};
mod face_tess;
mod cone;
mod ruled_band;
mod torus_band;
mod trimmed_torus;
mod rational_trim;
mod skew_cone_trim;
mod certified_trim;
mod orient;
mod sphere_atlas;
mod sphere_certificate;
pub mod pole_patch;
pub mod rectangle;
mod stride_encode;
pub mod face_memo;
pub mod scan_mesh;

use profile::*;
pub use triangulate::*;
pub use periodic::*;
pub use edge_sampling::*;
use face_tess::*;
use cone::tessellate_pointed_cone_fan;
use ruled_band::tessellate_ruled_band;
use sphere_atlas::*;
use pole_patch::*;
use rectangle::*;

/// `BREP_TESS_PINCH_CUSP` (default on, `=0` restores): the watertight mesher meets a face whose
/// boundary points touch at zero angle (a cusp) or a shell pinched to a point (
/// brep-bench tangent/midsphere-common and tangent/viviani-cut). Three parts:
/// - [`edge_sampling`]: a sphere chart plane an edge only TOUCHES at a sample (its
///   function is rounding noise there) is not crossed beside that sample, and a span
///   whose chord and midpoint are under 1e-6(1 + |p|) is not split (a hook at the
///   end of a tangent-touch edge);
/// - [`orient`]: two faces that emit the same triangle (the tip of a sliver between
///   two surfaces tangent at a pinch, spanned by the same three shared samples) are a
///   zero-thickness slab, and both copies are dropped before orientation.
#[deprecated(since = "0.40.0", note = "always on; removed in 0.41.0")]
pub fn pinch_cusp_enabled() -> bool {
    pinch_cusp_switch()
}

pub(crate) fn pinch_cusp_switch() -> bool {
    crate::switch!("BREP_TESS_PINCH_CUSP", true)
}

/// `BREP_TESS_SINGLE_PRECISION_TWINS` (default on, `=0` restores): the mesh is read at
/// single precision (STL, glTF, every GPU buffer), where two distinct vertices of different
/// faces can round to one point and weld, leaving the edges round them used four times. On a
/// body thinner than a float's spacing at its distance from the origin (brep-bench
/// tangent/thin-lens: two caps 1e-6 apart at x = 5, where floats are 4.8e-7 apart, meshed
/// as mirror images so each near-rim sample of one cap lies within 1e-10 of one of the other)
/// [`orient`] moves one vertex of each such pair a few float spacings along its tangent
/// plane, never one an edge sample shares, never by more than a tenth of its triangles'
/// heights.
#[deprecated(since = "0.40.0", note = "always on; removed in 0.41.0")]
pub fn single_precision_twins_enabled() -> bool {
    single_precision_twins_switch()
}

pub(crate) fn single_precision_twins_switch() -> bool {
    crate::switch!("BREP_TESS_SINGLE_PRECISION_TWINS", true)
}

pub use face_tess::triangulate_planar_region;
pub use orient::{
    tessellate_brep_for_export, tessellate_brep_watertight, tessellate_brep_watertight_checked,
    MAX_EXPORT_MESH_TRIANGLES,
};
pub use face_memo::clear as clear_face_memo;
// `scan_mesh_enabled` is deprecated (always on) and still re-exported until 0.41.0.
#[allow(deprecated)]
pub use scan_mesh::{enabled as scan_mesh_enabled, take_counts as take_scan_mesh_counts, ScanMeshScope};
pub(crate) use scan_mesh::scan_mesh_switch;
pub use stride_encode::tessellate_brep_watertight_face_stride_keyed;
pub use stride_encode::{
    sample_edge_polylines, sample_edges_encoded, tessellate_brep_watertight_face_stride,
    tessellate_brep_watertight_face_stride_with_samples,
};
