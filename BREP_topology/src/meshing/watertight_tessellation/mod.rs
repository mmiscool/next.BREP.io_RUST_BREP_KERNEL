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
mod purpose;
pub use purpose::*;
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
mod mesh_ids;
mod orient;
mod shared_chords;
mod sphere_atlas;
mod sphere_certificate;
mod sphere_lattice;
pub mod pole_patch;
pub mod rectangle;
mod stride_encode;
pub mod drawn_area;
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

pub use face_tess::triangulate_planar_region;
pub use orient::{
    tessellate_brep_for_export, tessellate_brep_watertight, tessellate_brep_watertight_checked,
    MAX_EXPORT_MESH_TRIANGLES,
};
pub use face_memo::clear as clear_face_memo;
pub use scan_mesh::{take_counts as take_scan_mesh_counts, ScanMeshScope};
pub use stride_encode::tessellate_brep_watertight_face_stride_keyed;
pub use stride_encode::{
    sample_edge_polylines, sample_edges_encoded, tessellate_brep_watertight_face_stride,
    tessellate_brep_watertight_face_stride_with_samples,
};
