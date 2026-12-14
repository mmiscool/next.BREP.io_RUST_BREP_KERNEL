//! An intersection fit near a sphere pole can drift off its cutting
//! plane. For a retried spherical stop, take the section at the same
//! azimuth on the actual circle shared by the two carriers.
use crate::{BrepSolid, FaceRecord, Vec3};
use std::cell::Cell;

thread_local! {
    static ON_CIRCLE: Cell<bool> = const { Cell::new(false) };
}

pub(in crate::fillet) fn on_circle<T>(build: impl FnOnce() -> T) -> T {
    struct Reset(bool);
    impl Drop for Reset {
        fn drop(&mut self) {
            ON_CIRCLE.with(|s| s.set(self.0));
        }
    }
    let _guard = Reset(ON_CIRCLE.with(|s| s.replace(true)));
    build()
}

pub(in crate::fillet) fn midpoint(
    solid: &BrepSolid,
    face: &FaceRecord,
    centre: Vec3,
    axis: Vec3,
    radius: f64,
    point: Vec3,
) -> Option<Vec3> {
    if !ON_CIRCLE.with(Cell::get) {
        return None;
    }
    let crate::AnalyticSurface::Plane { origin, .. } = face.surface.analytic()? else { return None };
    let height = origin.sub(centre).dot(axis);
    let rho = ((radius - height) * (radius + height)).sqrt();
    let offset = point.sub(centre);
    let radial = offset.sub(axis.scale(offset.dot(axis))).normalized().ok()?;
    let exact = centre.add(axis.scale(height)).add(radial.scale(rho));
    let band = crate::KernelTolerances::for_solid(solid, 1e-7).pcurve_consistency;
    if !(rho > 0. && exact.sub(point).length() <= band) {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_CHAMFER_SPHERE_STOP") {
        eprintln!("chamfer sphere stop: moved section {} onto its circle", exact.sub(point).length());
    }
    Some(exact)
}
