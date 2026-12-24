//! Fallbacks for chordal chamfers. Each attempt works on the original
//! solid. No candidate supplies a replacement diagnostic.
use super::*;

#[path = "chamfer_turned.rs"]
mod chamfer_turned;
#[path = "chamfer_round_stop.rs"]
mod chamfer_round_stop;
#[path = "chamfer_sphere_stop.rs"]
mod chamfer_sphere_stop;
#[path = "chamfer_disk.rs"]
mod chamfer_disk;
#[path = "chamfer_whole_rim.rs"]
mod chamfer_whole_rim;

/// The chamfer of a flat face's whole rim in place of `built`, the one-by-one
/// chamfer, where that took something else than the chamfer takes
/// (`chamfer_whole_rim.rs`).
pub(super) fn whole_rim_instead(solid: &BrepSolid, points: &[Vec3], names: Option<&[String]>, distances: [f64; 2], name: Option<&str>, built: &BrepSolid) -> Option<BrepSolid> {
    whole_rim_on().then(|| chamfer_whole_rim::instead(solid, points, names, distances, name, built)).flatten()
}

fn whole_rim_on() -> bool {
    crate::switch!("BREP_CHAMFER_WHOLE_RIM", false)
}

pub(super) struct Retries {
    track: bool,
    turned: bool,
    round: bool,
    sphere: bool,
    disk: bool,
    whole_rim: bool,
}

impl Retries {
    pub(super) fn enabled() -> Option<Self> {
        let track = crate::switch!("BREP_CHAMFER_RIM_TRACK", true);
        let turned = crate::switch!("BREP_CHAMFER_TURNED_RAIL", true);
        let round = crate::switch!("BREP_CHAMFER_ROUND_STOP", true);
        let sphere = crate::switch!("BREP_CHAMFER_SPHERE_STOP", true);
        let disk = crate::switch!("BREP_CHAMFER_SPHERE_DISK", true);
        let whole_rim = whole_rim_on();
        (track || turned || round || sphere || disk || whole_rim).then_some(Self { track, turned, round, sphere, disk, whole_rim })
    }

    pub(super) fn build(
        &self,
        solid: &BrepSolid,
        points: &[Vec3],
        names: Option<&[String]>,
        distances: [f64; 2],
        name: Option<&str>,
        first: &KernelRefusal,
    ) -> Option<BrepSolid> {
        // The spatial rails may fit while the UV curve misses the wall
        // across a span boundary. Keep the original acceptance floor.
        if self.track && crate::blend::is_pcurve_floor_refusal(first) {
            let [a, b] = distances;
            let result = crate::blend::with_pcurve_knot_retry(|| {
                chamfer_edges_asymmetric_once(solid, points, names, a, b, name)
            });
            if let Ok(body) = result {
                return Some(body);
            }
        }
        if distances.iter().any(|d| !d.is_finite() || *d <= 0.) {
            return None;
        }
        if self.turned && (matches!(&first.class, crate::RefusalClass::UnsupportedGeometry { what } if what == "setback_rail_leaves_face")
            || matches!(&first.class, crate::RefusalClass::NonConvergence { what } if what == "setback_station"))
        {
            if let Some(body) = chamfer_turned::retry(solid, points, names, distances, name) {
                return Some(body);
            }
        }
        if self.round && matches!(&first.class, crate::RefusalClass::InvalidInput { what } if what == "support_extent") {
            if let [point] = points {
                if let Some(body) = chamfer_round_stop::retry(solid, *point, distances, per_edge_name(names, name, 0)) {
                    return Some(body);
                }
            }
        }
        if self.disk && matches!(&first.class, crate::RefusalClass::UnsupportedGeometry { what } if what == "setback_far_side") {
            if let Some(recharted) = points.first().and_then(|p| chamfer_disk::rechart(solid, *p)) {
                let [a, b] = distances;
                let trial = chamfer_edges_asymmetric_once(&recharted, points, names, a, b, name);
                if let Ok(body) = trial {
                    if body.validate().is_empty() {
                        return Some(body);
                    }
                }
            }
        }
        if self.sphere && names.is_none() {
            if let Some(body) = chamfer_sphere_stop::retry(solid, points, distances, name) {
                return Some(body);
            }
        }
        self.whole_rim.then(|| chamfer_whole_rim::retry(solid, points, names, distances, name)).flatten()
    }
}
