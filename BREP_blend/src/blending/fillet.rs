//! Edge fillets and chamfers (Golovanov §4.9, §6.9–§6.11).
//!
//! The construction is the rolling-ball march with direct topology surgery
//! (`crate::blend`): the ball's tangency system is solved station by station,
//! the blend surface and its two contact rails are fitted through the
//! stations — exactly, as a cylinder patch or a revolution, where the
//! stations are rigid translates or rotations of one section — and the
//! mates are re-trimmed to the rails.  A whole selection is one job for the
//! stripe network (`blend/network.rs`): every stripe is marched against the
//! original solid and every shared vertex is solved before anything is cut —
//! a star is closed by a patch of the corner ball, a two-edge corner by the
//! seam between the two blends, a re-entrant corner by a horn torus, a
//! tangent pair by a flush join, and an unselected tangent continuation by a
//! cap.  No tool solid, no boolean.
//!
//! The older construction survives as the FALLBACK: build the §6.9
//! cross-section as a tool solid, extrude or revolve it along the edge, and
//! let the boolean perform the surgery (`fillet/tool.rs`). It is reached
//! where the march refuses by name, and by the group's sequential
//! composition (`Lane::CutterFirst`), whose remaining corner closures — the
//! mixed-convexity torus sectors and the N≥4 no-common-ball Coons fill —
//! reconstruct the corner from the cutter's output. Both are on their way
//! out.
//!
//! Diagnostic environment switches (all off by default, none change a
//! result that reaches the user through a different lane than the one
//! named):
//!   * `BREP_DEBUG_NETWORK=1` prints every network refusal and the seam
//!     residuals;
//!   * `BREP_NO_NETWORK=1` skips the network attempt so a selection can be
//!     compared against the composition;
//!   * `BREP_CUTTER_FIRST=1` restores the cutter's first turn on single
//!     edges for the same comparison;
//!   * `BREP_NO_THIRD_FACE_TRIM=1` skips the network's own restriction against
//!     a third face (`blend/restrict.rs`), so a selection can be compared
//!     against the cutter fallback it used to take, and so the restriction's
//!     own cost can be measured against a run without it;
//!   * `BREP_NO_BOSS_RESTRICT=1` skips the restriction's BOSS classes (a
//!     convex blend running into a boss standing out of its mate), for the
//!     same comparison.

pub use crate::topology::{BrepSolid, EdgeRecord, FaceRecord};
pub use crate::{
    boolean_operation, extrude_profile_brep, make_arc, make_line, revolve_profile_brep, revolve_profile_brep_seamed,
    BooleanOperation, BooleanOptions, NurbsCurve, Vec3,
};
pub use crate::{KernelRefusal, KernelStage, OrRefuse, RefusalClass};

#[path = "fillet/analyze.rs"]
pub mod analyze;
#[path = "fillet/convex_proof.rs"]
mod convex_proof;
#[path = "fillet/picked_rim.rs"]
pub mod picked_rim;
#[path = "fillet/arc_carrier.rs"]
mod arc_carrier;
#[path = "fillet/g2_prism.rs"]
mod g2_prism;
#[path = "fillet/section_rollover.rs"]
mod section_rollover;
#[path = "fillet/extended_eave_rim.rs"]
mod extended_eave_rim;
#[path = "fillet/corner_built.rs"]
mod corner_built;
#[path = "fillet/corner_note.rs"]
mod corner_note;
#[path = "fillet/sphere_rim.rs"]
mod sphere_rim;
#[path = "fillet/g2_turned.rs"]
mod g2_turned;
#[path = "fillet/torus_chart.rs"]
mod torus_chart;
#[path = "fillet/cone_sphere_chart.rs"]
mod cone_sphere_chart;
#[path = "fillet/conic_sphere_chart.rs"]
mod conic_sphere_chart;
#[path = "fillet/foot_kept.rs"]
mod foot_kept;
#[path = "fillet/ridden_rim.rs"]
mod ridden_rim;
#[path = "fillet/partial_ride.rs"]
mod partial_ride;
pub use ridden_rim::{with_clipped_rims, with_ridden_rims};
#[path = "fillet/faces.rs"]
mod faces;
pub use faces::fillet_faces;
#[path = "fillet/full_round.rs"]
mod full_round;
#[path = "fillet/plate_limit.rs"]
mod plate_limit;
#[path = "fillet/plate_arc_limit.rs"]
mod plate_arc_limit;
#[path = "fillet/parallel_walls.rs"]
mod parallel_walls;
#[path = "fillet/chamfer_extent.rs"]
mod chamfer_extent;
#[path = "fillet/chamfer_corners.rs"]
mod chamfer_corners;
#[path = "fillet/open_end.rs"]
mod open_end;
#[doc(hidden)]
pub use chamfer_corners::enabled as chamfer_corner_group;
#[path = "fillet/self_touch.rs"]
mod self_touch;
pub use self_touch::SELF_TOUCHING_EDGE_WHAT;
pub use parallel_walls::{pinch_refusal, PARALLEL_WALL_LIMIT_WHAT};
pub use full_round::full_round;
#[path = "fillet/linear_asym.rs"]
mod linear_asym;
pub use linear_asym::chamfer_edges_asymmetric_linear;
#[path = "fillet/chamfer_star.rs"]
mod chamfer_star;
#[path = "fillet/edges.rs"]
pub mod edges;
#[path = "fillet/wider_crease.rs"]
mod wider_crease;
#[path = "fillet/convex_core.rs"]
mod convex_core;
#[path = "fillet/convex_core_reduced.rs"]
mod convex_core_reduced;
#[path = "fillet/drafted_prism.rs"]
mod drafted_prism;
#[path = "fillet/setback_g2.rs"]
mod setback_g2;
pub use setback_g2::fillet_edges_setback_g2;
#[path = "fillet/planar_clip.rs"]
mod planar_clip;
#[path = "fillet/tool.rs"]
pub mod tool;
#[path = "fillet/wedge_void.rs"]
mod wedge_void;
#[path = "fillet/pivot_chain.rs"]
mod pivot_chain;
#[path = "fillet/end_pads.rs"]
mod end_pads;
#[path = "fillet/opposite_corner.rs"]
mod opposite_corner;
#[path = "fillet/end_wall.rs"]
mod end_wall;
#[path = "fillet/outline_extend.rs"]
mod outline_extend;
#[path = "fillet/vanishing.rs"]
mod vanishing;
#[path = "fillet/g1_support.rs"]
mod g1_support;
#[path = "fillet/flush_point.rs"]
mod flush_point;
#[path = "fillet/revolved_support.rs"]
mod revolved_support;
#[path = "fillet/spanned_sliver.rs"]
mod spanned_sliver;
#[path = "fillet/apex_split.rs"]
mod apex_split;
#[path = "fillet/periodic_reseam.rs"]
mod periodic_reseam;
#[path = "fillet/consumed_edge_trim.rs"]
mod consumed_edge_trim;
pub use periodic_reseam::wrapped_round_reseamed;
#[path = "fillet/pinned_ball.rs"]
mod pinned_ball;
#[path = "fillet/spine_first.rs"]
mod spine_first;
#[path = "fillet/corner_order.rs"]
mod corner_order;
#[path = "fillet/mixed_end_pads.rs"]
mod mixed_end_pads;

pub use edges::{
    chamfer_edge, chamfer_edge_angle, chamfer_edge_asymmetric, chamfer_edges_angle,
    chamfer_edges_asymmetric, chamfer_edges_asymmetric_as_selected, fillet_edge, fillet_edge_conic, fillet_edges, fillet_edges_conic, fillet_edges_conic_distances, fillet_edges_conic_setback, fillet_edges_reported, fillet_edges_reported_at_offset,
    fillet_edge_g2, fillet_edge_g2_quartic, fillet_edges_g2, fillet_edges_g2_quartic, fillet_edges_reentrant_miter, fillet_edges_radii, fillet_edges_setback, fillet_edges_variable, fillet_edges_variable_law, fillet_edges_variable_vertex_radii,
    BlendSelection,
};
pub use analyze::into_face_direction;
pub use analyze::{face_grid_classes, NearestFaceSide};
pub use analyze::{face_plane_normal, neighbour_carries_ball_sided};
pub use analyze::check_face_senses;

use analyze::{
    analyze_edge, check_blend_interference, check_blend_wall_loops, check_loop_self_crossings, check_mixed_concavity,
    check_support_extent, check_support_extent_clipping, concave_clip_face, concave_clip_outline, EdgeCross,
    EdgePath,
};
/// The dihedral scan, read by the fillet feature to skip a picked face's
/// smooth boundary edges.
pub use analyze::{scan_dihedral, DIHEDRAL_SCAN_STATIONS};
use edges::heal_edge_vertex_gaps;
use tool::{
    apply_tool, chamfer_angle_second_distance, chamfer_cross_section_offsets, fillet_or_chamfer,
    scaffold_tag, settle_cutter_scaffold, tool_ends_to_original_extent, Lane, ToolEnds,
    CUTTER_SCAFFOLD_NAME,
};
pub use edges::fillet_edges_variable_stops;

