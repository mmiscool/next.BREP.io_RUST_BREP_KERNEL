pub use crate::arrangement::Vec2;
use crate::spatial::{Aabb, Bvh};
pub use crate::topology::{BrepSolid, FaceRecord};
pub use crate::{intersect_curve_surface, make_line, project_point_to_surface, NurbsCurve, Vec3};
use serde::Serialize;

#[path = "classification/face_containment.rs"]
pub mod face_containment;
#[path = "classification/solid_classifier.rs"]
mod solid_classifier;

pub use face_containment::{
    containment_lane, horizon_cross_frame, horizon_turns, parameter_point_in_face, parameter_point_in_face_scan,
    trim_sample_count, trim_station, ContainmentLane, PolygonClass, NO_SPHERE_CHART_TRIM_SWITCH,
};
pub use face_containment::{containment_profile_begin, containment_profile_report, forget_prepared_faces};
pub use face_containment::{read_stored_trims, read_stored_trims_over, trim_chord_reaches, StoredTrims};
pub use face_containment::{parameter_point_in_face_prepared, prepared_face, PreparedFace};
pub use solid_classifier::{classify_point, PointClass, PointClassification, SolidClassifier};
pub use solid_classifier::{
    affine_ray_trim_uv_band_upper, classify_profile_begin, classify_profile_report,
    ray_trim_uv_band_upper, surface_uv_band,
};
