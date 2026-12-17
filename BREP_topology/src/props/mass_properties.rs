pub use crate::topology::{BrepSolid, EdgeRecord, FaceRecord, ShellRecord};
pub use crate::{NurbsCurve, NurbsSurface, Vec3};
use serde::Serialize;

/// Eight-station Gauss–Legendre on `[-1, 1]`. `pub` because
/// `brep/soundness.rs`'s vector-area closure integrates the trims with the
/// same rule the mass integrals use — one table, not a third copy of it.
pub const GAUSS_X: [f64; 8] = [
    -0.9602898564975363,
    -0.7966664774136267,
    -0.525532409916329,
    -0.18343464249564978,
    0.18343464249564978,
    0.525532409916329,
    0.7966664774136267,
    0.9602898564975363,
];
pub const GAUSS_W: [f64; 8] = [
    0.10122853629037669,
    0.22238103445337445,
    0.31370664587788727,
    0.362683783378362,
    0.362683783378362,
    0.31370664587788727,
    0.22238103445337445,
    0.10122853629037669,
];

#[derive(Clone, Copy)]
pub enum Integrand {
    Area,
    Volume,
    VolumeAbout(Vec3),
    /// Oriented vector area, integrated with the volume at the same stations.
    NormalX,
    NormalY,
    NormalZ,
    /// Divergence-theorem first moments: ∫x dV = ∮ (x²/2)·nx dA, etc.
    MomentX,
    MomentY,
    MomentZ,
    /// Second moments: ∫x² dV = ∮ (x³/3)·nx dA, etc.
    SecondXX,
    SecondYY,
    SecondZZ,
    /// Products: ∫xy dV = ∮ (x²y/2)·nx dA, ∫xz, ∫yz analogously.
    ProductXY,
    ProductXZ,
    ProductYZ,
    /// The first moments about a reference point `r`, by axis (0 = x, 1 = y,
    /// 2 = z): `∫(x − r_x) dV = ∮ ((x − r_x)²/2)·nx dA`, etc. Read about a
    /// point of the body, they do not grow with the body's distance from the
    /// origin (`VolumeAbout`'s reason).
    MomentAbout(usize, Vec3),
    /// Second moments about `r`, by axis: `∫(x − r_x)² dV = ∮ ((x − r_x)³/3)·nx dA`.
    SecondAbout(usize, Vec3),
    /// Products about `r`, by pair (0 = xy, 1 = xz, 2 = yz):
    /// `∫(x − r_x)(y − r_y) dV = ∮ ((x − r_x)²(y − r_y)/2)·nx dA`, etc.
    ProductAbout(usize, Vec3),
}

/// A bounded, per-solid memo for exact area and volume. Geometry edits are
/// detected by the face-set content identity; callers never invalidate it.
/// The contents are private so external code cannot supply a fabricated result.
/// `full` holds the moments too (`BREP_MASS_MOMENTS_MEMO`), under the same
/// identity and the sphere caps route it was read under. The optional
/// Boolean operand reading is kept separately and also checks the read
/// policy before use.
#[derive(Clone, Debug, Default)]
pub struct MassPropertiesCache {
    pub entry: std::cell::Cell<Option<(FaceSetIdentity, MassProperties)>>,
    pub full: std::cell::Cell<Option<(FaceSetIdentity, crate::env_read::Mode, FullMassProperties)>>,
    operand: std::cell::Cell<Option<operand_memo::Reading>>,
    // The polygon proof reads vertices and 3D edges as well as face nets.
    // Keep its optional, full-content-keyed result separate from both memos.
    polyhedral: std::cell::RefCell<Option<Box<PolyhedralReading>>>,
}

#[derive(Clone, Debug)]
struct PolyhedralReading {
    identity: (u64, u64),
    properties: FullMassProperties,
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct MassProperties {
    pub surface_area: f64,
    pub volume: f64,
}

#[derive(Clone, Copy, Debug, Serialize)]
pub struct FullMassProperties {
    pub surface_area: f64,
    pub volume: f64,
    /// Volume centroid (unit density center of mass).
    pub centroid: Vec3,
    /// Inertia tensor about the centroid for unit density, row-major
    /// [[Ixx, Ixy, Ixz], [Ixy, Iyy, Iyz], [Ixz, Iyz, Izz]].
    pub inertia: [[f64; 3]; 3],
    /// Principal moments of inertia (eigenvalues of `inertia`) at unit
    /// density, sorted ASCENDING: `principal_moments[0] <= [1] <= [2]`.
    /// Golovanov §8.11.
    pub principal_moments: [f64; 3],
    /// Principal axes of inertia (eigenvectors of `inertia`), one per row:
    /// `principal_axes[i]` is the unit axis whose moment is
    /// `principal_moments[i]`. The three axes are orthonormal and arranged as
    /// a RIGHT-HANDED frame (determinant +1); the sign of the third axis is
    /// fixed to enforce handedness. Density-independent.
    pub principal_axes: [[f64; 3]; 3],
}

/// Mass properties scaled to a physical density (Golovanov §8.11). The
/// underlying `FullMassProperties` is a UNIT-density geometric result; here
/// `mass = density * volume` and every inertia quantity scales linearly with
/// density (`inertia = density * geometric_inertia`). The centroid and the
/// principal AXES are density-independent; only the principal MOMENTS and the
/// mass scale with density.
#[derive(Clone, Copy, Debug, Serialize)]
pub struct DensityMassProperties {
    /// Density used to scale the geometric (unit-density) properties.
    pub density: f64,
    /// `mass = density * volume`.
    pub mass: f64,
    pub surface_area: f64,
    pub volume: f64,
    /// Center of mass (identical to the unit-density centroid).
    pub centroid: Vec3,
    /// Centroidal inertia tensor `= density * geometric_inertia`, row-major.
    pub inertia: [[f64; 3]; 3],
    /// Principal moments `= density * geometric_principal_moments`, ascending.
    pub principal_moments: [f64; 3],
    /// Principal axes (identical to the unit-density axes; density-invariant).
    pub principal_axes: [[f64; 3]; 3],
}

impl FullMassProperties {
    /// Scale the unit-density geometric result to a physical `density`
    /// (Golovanov §8.11): `mass = density * volume`, `inertia` and the
    /// principal moments scale by `density`, while the centroid and principal
    /// axes are unchanged. Panics only on a non-finite density is avoided —
    /// callers should pass a finite, positive density; a zero density yields a
    /// massless (all-zero inertia) result, which is well defined.
    pub fn with_density(&self, density: f64) -> DensityMassProperties {
        let scale = |matrix: [[f64; 3]; 3]| {
            let mut out = [[0.0f64; 3]; 3];
            for row in 0..3 {
                for column in 0..3 {
                    out[row][column] = density * matrix[row][column];
                }
            }
            out
        };
        DensityMassProperties {
            density,
            mass: density * self.volume,
            surface_area: self.surface_area,
            volume: self.volume,
            centroid: self.centroid,
            inertia: scale(self.inertia),
            principal_moments: [
                density * self.principal_moments[0],
                density * self.principal_moments[1],
                density * self.principal_moments[2],
            ],
            principal_axes: self.principal_axes,
        }
    }
}


/// Per-call counters for the trimmed-face integrator, printed to stderr when
/// `BREP_PROFILE` is set (the switch `boolean.<stage>_ms` and `imprint.*`
/// use). One line per `solid_mass_properties` / `solid_signed_volume` /
/// `solid_mass_properties_full` call: which route each trimmed face took,
/// how many quadrature stations the cells, the boundary triangles and the
/// chord-arc correction cost, and the wall time of each part. Native only in
/// practice (no env vars in wasm); when the switch is off every counter is a
/// thread-local flag test.
#[path = "mass_properties/profile.rs"]
mod profile;
pub use profile::mass_profile;
pub use profile::{mass_caller, MassCaller};

/// The content identity of the face set an integrator call reads — the
/// instrument behind the sign-check pairing, and the key a served value is
/// checked against.
#[path = "mass_properties/identity.rs"]
mod identity;
#[path = "mass_properties/operand_memo.rs"]
mod operand_memo;

#[path = "mass_properties/cell_memo.rs"]
pub mod cell_memo;
pub use cell_memo::clear as clear_cell_memo;
#[path = "mass_properties/integration.rs"]
pub mod integration;
#[path = "mass_properties/measures.rs"]
pub mod measures;
#[path = "mass_properties/polygons.rs"]
pub mod polygons;
/// Which Gauss–Legendre rule reads one span, and where it is cut: the answer
/// is the span's own WEIGHTS, because a fixed-order rule is exact for a
/// polynomial integrand and a rational one is not.
#[path = "mass_properties/rule.rs"]
pub mod rule;
#[path = "mass_properties/ruled_revolution.rs"]
mod ruled_revolution;
#[path = "mass_properties/solid_props.rs"]
pub mod solid_props;
/// A sphere face trimmed only by circles, read in closed form.
#[path = "mass_properties/sphere_caps.rs"]
pub mod sphere_caps;
#[path = "mass_properties/sphere_sign.rs"]
pub mod sphere_sign;
#[path = "mass_properties/trimmed.rs"]
pub mod trimmed;
#[path = "mass_properties/winding.rs"]
pub mod winding;
#[path = "mass_properties/torus.rs"]
pub mod torus;

pub use integration::*;
pub use measures::*;
pub use polygons::*;
pub use trimmed::*;

pub use integration::parameter_space_area;
// The two span helpers `brep/soundness.rs`'s vector-area closure shares with
// the mass integrals: the surface's knot levels, and a pcurve's spans cut
// wherever it crosses one. A boundary integral read across a knot line is the
// same 0.3%-off reading `winding_loops_integral` documents.
pub use integration::surface_breaks;
pub use winding::split_at_surface_breaks;
pub use measures::{
    curve_arc_length, edge_arc_length, face_area, face_boundary_length,
    face_volume_contribution, solid_edge_length_total,
};
#[allow(deprecated)] // re-exports sign_coarse_thin_enabled, deprecated in 0.40.0
pub use solid_props::{
    solid_mass_properties, solid_mass_properties_full, solid_mass_properties_query,
    signed_volume_against, solid_signed_volume, solid_signed_volume_for_sign,
    solid_sign_coarse_certificate, solid_sign_coarse_certificate_exact_declined, sign_coarse_thin_enabled, CoarseSign, COARSE_SIGN_DEPTH,
};
pub use solid_props::shell_signed_volume;
#[doc(hidden)]
pub use operand_memo::reuse_operand_measurement;
pub use polygons::trim_polygons;
pub use identity::{face_set_identity, FaceSetIdentity};
pub use identity::{carrier_residual_identity, coedge_use_identity, edge_claim_identity, hash_curve, hash_face, hash_surface, identity_with_model, TwoLane};
