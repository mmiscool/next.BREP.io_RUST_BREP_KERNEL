//! Chord proof and subdivision sizes for the certified sphere atlas.

use super::scan_mesh::{triangle_bound, FaceBound};
use crate::{make_arc, make_revolution, NurbsSurface, SphereAtlas, Vec3};
use std::f64::consts::{FRAC_PI_2, SQRT_2, TAU};

pub(super) fn mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_SPHERE_ATLAS_CERTIFIED_CHORD", true)
}

#[derive(Clone, Copy)]
pub(super) struct Certificate {
    atlas: SphereAtlas,
    carrier_slack: f64,
}

impl Certificate {
    pub(super) fn recognize(surface: &NurbsSurface, atlas: SphereAtlas) -> Option<Self> {
        let axis = atlas.basis[2];
        let first = surface.control_points.first()?.first()?.point().ok()?;
        let polar = if first.sub(atlas.centre).dot(axis) < 0.0 {
            axis
        } else {
            axis.scale(-1.0)
        };
        let meridian = make_arc(
            atlas.centre,
            atlas.basis[0],
            polar,
            atlas.radius,
            -FRAC_PI_2,
            FRAC_PI_2,
        )
        .ok()?;
        let reference = make_revolution(atlas.centre, axis, &meridian, TAU).ok()?;
        if reference.knots_u != surface.knots_u || reference.knots_v != surface.knots_v {
            return None;
        }

        // For a common nonnegative spline basis, the difference of the two
        // rational surfaces is bounded by the largest homogeneous position
        // difference, plus the weight difference times the reference hull's
        // radius, divided by the smallest actual weight.
        let mut delta: f64 = 0.0;
        let mut weight_delta: f64 = 0.0;
        let mut minimum = f64::INFINITY;
        let mut hull: f64 = 0.0;
        for (p, q) in surface
            .control_points
            .iter()
            .flatten()
            .zip(reference.control_points.iter().flatten())
        {
            let dw = p.w - q.w;
            let difference = Vec3::new(p.x - q.x, p.y - q.y, p.z - q.z).sub(atlas.centre.scale(dw));
            delta = delta.max(difference.length());
            weight_delta = weight_delta.max(dw.abs());
            minimum = minimum.min(p.w);
            hull = hull.max(q.point().ok()?.sub(atlas.centre).length());
        }
        let rounding = 256.0 * f64::EPSILON * (1.0 + atlas.radius + atlas.centre.length());
        let carrier_slack = (delta + weight_delta * hull) / minimum + rounding;
        (minimum > 0.0 && carrier_slack.is_finite()).then_some(Self {
            atlas,
            carrier_slack,
        })
    }

    pub(super) fn triangle(self, corners: [Vec3; 3]) -> f64 {
        triangle_bound(
            &FaceBound::Sphere {
                centre: self.atlas.centre,
                radius: self.atlas.radius,
            },
            corners,
        )
        .map_or(f64::INFINITY, |bound| bound + self.carrier_slack)
    }

    pub(super) fn distance_lower(self, point: Vec3) -> f64 {
        ((point.sub(self.atlas.centre).length() - self.atlas.radius).abs() - self.carrier_slack).max(0.0)
    }

    pub(super) fn divisions(self, chord: f64) -> Option<(usize, usize)> {
        let available = chord - self.carrier_slack;
        if !(available > 0.0) {
            return None;
        }
        // Radius * (1 - cos(step/2)); the sine form avoids cancellation
        // on a metre-scale sphere with a small absolute chord.
        let step = 4.0
            * (available / (2.0 * self.atlas.radius))
                .sqrt()
                .min(1.0)
                .asin();
        let edge_arc = 2.0 * SQRT_2.recip().atan();
        // Leave room for the removal of generated points beside pinned trim
        // stations. The actual merged seam segments are checked separately.
        let seam = (1.75 * edge_arc / step).ceil().max(2.0) as usize;
        let grid = (1.08 * SQRT_2 * FRAC_PI_2 / step).ceil().max(2.0) as usize;
        (seam <= 2048 && grid <= 2048).then_some((seam, grid + grid % 2))
    }

    pub(super) fn mesh_stats(
        self,
        mesh: &crate::Mesh,
        first: usize,
        chord: f64,
    ) -> (usize, usize, f64, f64) {
        let count = (mesh.indices.len() - first) / 3;
        let mut outside = 0;
        let mut maximum: f64 = 0.0;
        let mut sum = 0.0;
        for bound in self.mesh_bounds(mesh, first) {
            outside += usize::from(bound > chord);
            maximum = maximum.max(bound);
            sum += bound;
        }
        (count, outside, maximum, sum / count.max(1) as f64)
    }

    pub(super) fn accepts_mesh(self, mesh: &crate::Mesh, first: usize, chord: f64) -> bool {
        mesh.indices.len() > first && self.mesh_bounds(mesh, first).all(|bound| bound <= chord)
    }

    fn mesh_bounds(self, mesh: &crate::Mesh, first: usize) -> impl Iterator<Item = f64> + '_ {
        let positions = mesh.positions.as_chunks::<3>().0;
        mesh.indices[first..]
            .as_chunks::<3>()
            .0
            .iter()
            .map(move |triangle| {
                self.triangle(triangle.map(|index| {
                    let [x, y, z] = positions[index as usize];
                    Vec3::new(x, y, z)
                }))
            })
    }
}

