//! The first interval in material, even when a fixed stride would skip it.

use super::ray_through_box;
use crate::{make_line, spatial::Aabb, BrepSolid, NurbsSurface, PointClass, SolidClassifier, Vec3};
use brep_geometry::exact_line_surface::exact_line_surface_seeds;

pub(super) fn choose(solid: &BrepSolid, samples: &[Vec3], axis: Vec3) -> Option<Vec3> {
    let r = brep_topology::Resolution::of(&[solid])?.r;
    // The classifier's On band is ten times the input tolerance. Use the
    // bounded source resolution for that band (tolerance rule B).
    let tolerance = r / 10.0;
    let classifier = SolidClassifier::new(solid, tolerance).ok()?;
    let mut faces = Vec::new();
    for face in solid.shells.iter().flat_map(|s| &s.faces) {
        // These boxes only clip the rays. They never set the resolution.
        let bounds = Aabb::from_surface_controls(&face.surface).ok()?.expanded(r);
        faces.push((&face.surface, bounds));
    }
    let score = |direction: Vec3| {
        let mut hits = 0usize;
        let mut sum = 0.0;
        for &sample in samples {
            if let Entry::Hit(distance) = first_hit(&faces, &classifier, sample, direction, tolerance)? {
                hits += 1;
                sum += distance;
            }
        }
        Some((hits, sum))
    };
    let opposite = axis.scale(-1.0);
    let (a, da) = score(axis)?;
    let (b, db) = score(opposite)?;
    match a.cmp(&b) {
        std::cmp::Ordering::Greater => Some(axis),
        std::cmp::Ordering::Less => Some(opposite),
        std::cmp::Ordering::Equal if (da - db).abs() > a as f64 * r => {
            Some(if da < db { axis } else { opposite })
        }
        _ => None,
    }
}

enum Entry {
    Miss,
    Hit(f64),
}

/// A bounded solid can change membership only at a carrier root. Extra
/// roots outside a trim merely subdivide an interval. Classifying inside
/// each interval also ignores a touch that never enters material.
/// None means incomplete root coverage or ambiguous membership.
fn first_hit(
    faces: &[(&NurbsSurface, Aabb)],
    classifier: &SolidClassifier<'_>,
    sample: Vec3,
    direction: Vec3,
    tolerance: f64,
) -> Option<Entry> {
    let mut cuts = vec![0.0];
    for (surface, bounds) in faces {
        let Some((start, end)) = ray_through_box(sample, direction, bounds) else {
            continue;
        };
        let at = |t| sample.add(direction.scale(t));
        let line = make_line(at(start), at(end)).ok()?;
        for root in exact_line_surface_seeds(&line, surface, tolerance)? {
            cuts.push(start + (end - start) * root);
        }
    }
    cuts.sort_unstable_by(f64::total_cmp);
    cuts.dedup();
    for span in cuts.windows(2) {
        let mid = sample.add(direction.scale((span[0] + span[1]) * 0.5));
        match classifier.classify(mid).ok()?.class {
            PointClass::In => return Some(Entry::Hit(span[0])),
            PointClass::Out => {}
            PointClass::On => return None,
        }
    }
    Some(Entry::Miss)
}
