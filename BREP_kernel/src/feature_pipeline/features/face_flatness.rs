use crate::{BrepSolid, NurbsSurface};

/// Whether face `face_id` of `solid` is flat: its normal the same, sense and
/// all, over a 5 × 5 grid of its parameter domain (a sample with no normal,
/// at a collapsed corner, is passed over).
pub(super) fn face_is_flat(solid: &BrepSolid, face_id: u64) -> bool {
    let Some(face) = solid
        .shells
        .iter()
        .flat_map(|s| s.faces.iter())
        .find(|f| f.id == face_id)
    else {
        return false;
    };
    let (Ok([u0, u1]), Ok([v0, v1])) = (face.surface.domain_u(), face.surface.domain_v()) else {
        return false;
    };
    let Ok(centre) = face.surface.normal(0.5 * (u0 + u1), 0.5 * (v0 + v1)) else {
        return false;
    };
    (0..5).all(|i| {
        (0..5).all(|j| {
            let (u, v) = (
                u0 + (u1 - u0) * i as f64 / 4.0,
                v0 + (v1 - v0) * j as f64 / 4.0,
            );
            face.surface
                .normal(u, v)
                .map_or(true, |normal| normal.dot(centre) >= 1.0 - 1e-9)
        })
    })
}

/// A plane reference needs a single plane containing the whole patch. Its
/// normal alone (even signed) does not bound the sag of a broad shallow arc.
/// Accept a planar-equivalent patch within modelling noise even if the
/// parameterisation turns sharply near a singularity.
pub(super) fn curved(surface: &NurbsSurface, normal: crate::Vec3) -> Result<bool, String> {
    let [u0, u1] = surface.domain_u()?;
    let [v0, v1] = surface.domain_v()?;
    let origin = surface.evaluate((u0 + u1) * 0.5, (v0 + v1) * 0.5)?;
    let mut points = Vec::with_capacity(25);
    let mut turns = false;
    for i in 0..=4 {
        for j in 0..=4 {
            let u = u0 + (u1 - u0) * i as f64 / 4.;
            let v = v0 + (v1 - v0) * j as f64 / 4.;
            points.push(surface.evaluate(u, v)?);
            turns |= surface
                .normal(u, v)
                .is_ok_and(|n| n.dot(normal) < 1. - 1e-9);
        }
    }
    let extent = crate::model_scale(points.iter().copied());
    let tolerance = (1e-9 * extent).max(1e-7);
    let deviation = points
        .iter()
        .map(|p| p.sub(origin).dot(normal).abs())
        .fold(0., f64::max);
    Ok(deviation > tolerance || (turns && deviation > 1e-7))
}

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_FACE_FRAME_FLAT", true)
}

pub(super) fn tangent_cylinder(surface: &NurbsSurface) -> bool {
    matches!(surface.analytic(), Some(crate::AnalyticSurface::RuledRevolution{rho0,rho1,..}) if rho0 == rho1)
        && matches!(
            surface.closed_directions(),
            Ok((true, false) | (false, true))
        )
}
