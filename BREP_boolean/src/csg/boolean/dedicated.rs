//! Dedicated booleans: routes a crate that builds a kind of solid registers
//! for booleans of two such solids (the swept tori of `BREP_construction`,
//! `BREP_SWEEP_TUBE_BOOLEAN`). A route recognises its operands itself and
//! answers `None` for any other pair. That is a miss, and the general boolean
//! runs as before. With no route registered nothing changes.
use super::{BooleanOperation, BrepSolid, KernelRefusal};

/// A dedicated boolean: `None` where it does not recognise both operands.
pub type DedicatedBoolean = fn(&BrepSolid, &BrepSolid, BooleanOperation) -> Option<Result<BrepSolid, KernelRefusal>>;

static ROUTES: std::sync::RwLock<Vec<DedicatedBoolean>> = std::sync::RwLock::new(Vec::new());

/// Register `route` (once; registering it again is a no-op).
pub fn register_dedicated_boolean(route: DedicatedBoolean) {
    if let Ok(mut routes) = ROUTES.write() {
        if !routes.iter().any(|known| *known as usize == route as usize) {
            routes.push(route);
        }
    }
}

/// The switch every dedicated route runs under (`BREP_SWEEP_TUBE_BOOLEAN`,
/// on unless =0). Off, a boolean reads only this cached flag here: the
/// registry is not read and the exact-sections scope is not consulted.
#[deprecated(since = "0.40.0", note = "always on; removed in 0.41.0")]
pub fn dedicated_booleans_on() -> bool {
    dedicated_booleans_on_switch()
}

pub(crate) fn dedicated_booleans_on_switch() -> bool {
    crate::switch!("BREP_SWEEP_TUBE_BOOLEAN", true)
}

/// The first registered route's answer for this pair, if any recognises it.
pub(super) fn dedicated(first: &BrepSolid, second: &BrepSolid, operation: BooleanOperation) -> Option<Result<BrepSolid, KernelRefusal>> {
    if !dedicated_booleans_on_switch() {
        return None;
    }
    let routes: Vec<DedicatedBoolean> = ROUTES.read().ok()?.clone();
    routes.into_iter().find_map(|route| route(first, second, operation))
}
