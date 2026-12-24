//! Join nested, uncut torus skins without a Boolean or a pairwise mesh scan.
use super::*;

const ROUND: f64 = 128. * f64::EPSILON;

struct Tube {
    center: Vec3,
    axis: Vec3,
    major: f64,
    radius: f64,
}

impl Tube {
    fn read(face: &FaceRecord) -> Option<Self> {
        let crate::AnalyticSurface::Torus {
            frame,
            major_radius,
            minor_radius,
        } = face.surface.analytic()?
        else {
            return None;
        };
        Some(Self {
            center: frame.origin,
            axis: frame.axis,
            major: *major_radius,
            radius: *minor_radius,
        })
    }

    fn certified(solid: &BrepSolid) -> Option<Self> {
        let [shell] = solid.shells.as_slice() else {
            return None;
        };
        let [face] = shell.faces.as_slice() else {
            return None;
        };
        if !face.same_sense || !whole_chart(solid, face) {
            return None;
        }
        let tube = Self::read(face)?;
        let report = crate::solid_self_intersections(
            solid,
            crate::SelfIntersectionOptions::for_solid(solid),
        )
        .ok()?;
        if report.certificate != Some("exact_torus_face") || report.is_flagged() {
            return None;
        }
        // Check the controls in the circle's local frame as well. The
        // single-face certificate verifies the chart and layout. Identical
        // positive weights make the pointwise displacement a convex
        // combination of these Euclidean control displacements.
        let local =
            crate::make_torus_surface(Vec3::default(), tube.axis, tube.major, tube.radius).ok()?;
        let error = ROUND * (tube.major + tube.radius);
        for (row, ideal) in face
            .surface
            .control_points
            .iter()
            .zip(&local.control_points)
        {
            for (p, q) in row.iter().zip(ideal) {
                // Subtract the weighted center before dividing by w.
                // Fused subtraction avoids rounding at world scale.
                let delta = Vec3::new(
                    (-tube.center.x).mul_add(p.w, p.x) - q.x,
                    (-tube.center.y).mul_add(p.w, p.y) - q.y,
                    (-tube.center.z).mul_add(p.w, p.z) - q.z,
                );
                if p.w != q.w || !(delta.length() <= error * p.w) {
                    return None;
                }
            }
        }
        Some(tube)
    }

    fn separated(&self, moved: &Self, distance: f64) -> bool {
        // Distance to a fixed circle is 1-Lipschitz. Each ideal skin
        // has constant distance r from its circle. Moving the center,
        // changing R and tilting the axis displaces the circle by at most
        // the sum of the three errors below. Require ample room for both
        // control nets, both frame reads and floating point arithmetic.
        let error = ROUND * (self.major + self.radius.max(moved.radius));
        let margin = 32. * error;
        self.center.sub(moved.center).length() <= error
            && self.axis.sub(moved.axis).length() <= ROUND
            && (self.major - moved.major).abs() <= error
            && (self.radius - distance - moved.radius).abs() <= error
            && self.radius.min(moved.radius) > margin
            && self.major.min(moved.major) - self.radius.max(moved.radius) > margin
            && (self.radius - moved.radius).abs() > margin
    }
}

pub(super) fn join(
    source: &BrepSolid,
    body: &BrepSolid,
    distance: f64,
) -> Option<OffsetShellResultRecord> {
    let original = Tube::certified(source)?;
    let moved = Tube::certified(body)?;
    if !original.separated(&moved, distance) {
        return None;
    }
    let (outer, inner, roles) = if distance > 0. {
        (
            source,
            body,
            [OffsetFaceRole::Source, OffsetFaceRole::Offset],
        )
    } else {
        (
            body,
            source,
            [OffsetFaceRole::Offset, OffsetFaceRole::Source],
        )
    };
    let mut void = inner.clone();
    crate::offset_shell::flip_all_faces(&mut void).ok()?;
    let solid = crate::boolean::concatenate_disjoint_solids(outer, &void);
    let [outside, cavity] = solid.shells.as_slice() else {
        return None;
    };
    let ([a], [b]) = (outside.faces.as_slice(), cavity.faces.as_slice()) else {
        return None;
    };
    if !a.same_sense || b.same_sense || !solid.validate().is_empty() {
        return None;
    }

    // Read back the signed carrier volumes, 2 pi² R r², and compare
    // against the factored band volume from the request. Keep the
    // relative tolerance of check_closed_volume.
    let volume = |t: Tube| 2. * std::f64::consts::PI.powi(2) * t.major * t.radius.powi(2);
    let measured = volume(Tube::read(a)?) - volume(Tube::read(b)?);
    let expected = 2.
        * std::f64::consts::PI.powi(2)
        * original.major
        * distance.abs()
        * (2. * original.radius - distance);
    if !(expected.is_finite() && expected > 0. && (measured - expected).abs() <= 1e-9 * expected) {
        return None;
    }
    let face_images = roles
        .into_iter()
        .map(|role| OffsetShellFaceImageRecord {
            role,
            source_face_id: source.shells[0].faces[0].id,
        })
        .collect();
    Some(OffsetShellResultRecord { solid, face_images })
}
