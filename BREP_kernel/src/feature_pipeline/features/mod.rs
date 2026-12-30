//! Feature execution and schemas, grouped by modeling operation.
//! Shared parameter readers and solid finalization live in [`common`].

mod face_flatness;
pub mod common;

// Basic primitives.
pub mod cube;
pub mod sphere;

// Assemblies: one placed parts-library instance (ACOMP).
pub mod assembly_component;

// Solid-producing primitives.
pub mod cone;
pub mod cylinder;
pub mod gear;
pub mod nurbs_solid;
pub mod pyramid;
pub mod polyhedron;
pub mod hull;
pub mod minkowski;
pub(crate) mod minkowski_pieces;
pub mod torus;
pub mod transform_bake;

// Construction geometry and editable curves.
pub mod datum;
pub mod helix;
mod helix_start;
pub mod spline;
pub mod waypoint;
pub mod weld;
pub mod member;
pub mod member_bend;
pub mod frame_plate;
mod frame_sides;
pub(crate) mod weld_names;
pub mod weldment_cut;
pub mod face_profile;
pub mod plane;
pub mod sketch;
pub mod sketch3d;

// Add-material.
pub mod extrude;
mod extrude_up_to;
mod extrude_zero_leg;
pub mod fill;
pub mod loft;
mod loft_round_starts;
pub mod path_sweep;
pub mod revolve;
pub mod rib;
pub mod sweep;
pub mod tube;

// Edit / boolean / transform.
pub mod boolean;
pub mod mirror;
pub mod pattern;
mod pattern_edge_axis;
pub mod assembly_pattern;
pub mod split;
pub mod split_face;
pub mod emboss;
pub mod transform;

// Dressups.
pub mod chamfer;
pub mod delete_face;
pub mod refit_faces;
pub mod deform_face;
pub mod draft;
pub mod sew_to_solid;
pub mod fillet;
mod hole_offset;
pub mod hole;
pub mod offset_face;
pub mod offset_shell;
pub(crate) mod offset_shell_wall_groups;
pub mod push_face;
pub mod thicken;
pub mod transform_face;

// Imported geometry and sheet metal.
pub mod import3d;
pub mod sheet_metal_contour_flange;
pub mod sheet_metal_closed_corner;
pub mod sheet_metal_corner;
pub mod sheet_metal_cutout;
pub mod sheet_metal_flange;
pub mod sheet_metal_hem;
pub mod sheet_metal_mirror;
pub mod sheet_metal_tab;
pub mod sheet_metal_unfold;
