//! The inward parallel body of a cone with a tangent spherical end.
//! In a meridian, after the two shifted flanks meet below the cap centre,
//! the spherical end no longer bounds the cavity.

use super::{grown_provenance, read_half_section, AnalyticSurface, BrepSolid, OffsetShellResultRecord, Piece, P2};

pub(crate) fn tip_cavity(source: &BrepSolid, depth: f64) -> Option<OffsetShellResultRecord> {
    let [shell] = source.shells.as_slice() else { return None };
    if shell.faces.len() != 3 || !depth.is_finite() || depth <= super::super::MINIMUM_DISTANCE {
        return None;
    }
    let mut base_id = None;
    let mut side_id = None;
    for face in &shell.faces {
        match face.surface.analytic()? {
            AnalyticSurface::Plane { .. } => base_id = Some(face.id),
            AnalyticSurface::RuledRevolution { .. } => side_id = Some(face.id),
            AnalyticSurface::Sphere { radius, .. } if depth > *radius => {}
            _ => return None,
        }
    }
    let (base_id, side_id) = (base_id?, side_id?);
    let (axis, mut chain) = read_half_section(source, true, false).ok()??;
    if matches!(chain.first(), Some(Piece::Arc { .. })) {
        chain = chain.iter().rev().map(Piece::reversed).collect();
    }
    let [Piece::Line { start: base, end: rim }, Piece::Line { end: joint, .. }, Piece::Arc {
        center,
        radius,
        end: pole,
        ccw,
        ..
    }] = chain.as_slice()
    else {
        return None;
    };
    let band = 1e-9 * crate::solid_scale(source).max(1.0);
    let sign = (joint.z - rim.z).signum();
    let rise = (joint.z - rim.z).abs();
    let run = rim.rho - joint.rho;
    if rise <= band
        || run <= band
        || joint.rho <= band
        || (base.z - rim.z).abs() > band
        || base.rho > band
        || center.rho > band
        || depth <= radius + band
        || *ccw != (sign > 0.0)
        || (pole.z - center.z) * sign <= band
    {
        return None;
    }

    // Require the radius to the joint to be the outward normal of the
    // flank. With that tangency the cap is the envelope of the intervening
    // supporting lines. For depth > radius their shifted half-planes all
    // contain the new tip, since the flank normal has least axial component.
    let length = rise.hypot(run);
    let normal = P2 {
        rho: rise / length,
        z: sign * run / length,
    };
    if joint.sub(center.add(normal.scale(*radius))).length() > band {
        return None;
    }
    // Move the disk in by depth and the flank in along its normal.
    let inner_r = rim.rho - depth * (length + run) / rise;
    let height = inner_r * rise / run;
    if inner_r <= band || height <= band || height + depth >= (center.z - base.z) * sign || !source.validate().is_empty() {
        return None;
    }
    let direction = axis.axis.scale(sign);
    let origin = axis.to_3d(*base, 0.0).add(direction.scale(depth));
    let solid = crate::make_cone_brep(origin, direction, inner_r, 0.0, height).ok()?;
    if !solid.validate().is_empty() {
        return None;
    }
    let face_images = grown_provenance(source, &solid, -depth);
    if face_images.len() != 2
        || ![base_id, side_id]
            .iter()
            .all(|id| face_images.iter().any(|f| f.source_face_id == *id))
    {
        return None;
    }
    Some(OffsetShellResultRecord { solid, face_images })
}
