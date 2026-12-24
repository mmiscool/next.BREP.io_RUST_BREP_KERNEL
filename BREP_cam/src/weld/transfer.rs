//! Offline clearance screening for the straight contact-tip link between joints.
use crate::geom::{segment_triangle_distance, triangle_distance_to_point};
use crate::model::{Bounds3, Point3};
use crate::{MeshSnapshot, Tolerance};
use std::collections::BTreeMap;

/// Earliest contact parameter in [0, 1], per named body in the mesh.
/// The radius is a review clearance around the contact tip. Geometry is the
/// supplied tessellation. This query has no torch-body or machine model.
pub fn tip_contacts(
    mesh: &MeshSnapshot,
    from: Point3,
    to: Point3,
    radius: f64,
) -> BTreeMap<String, f64> {
    let eps = Tolerance::default().distance_eps;
    let threshold = radius + eps;
    let swept = Bounds3::from_points([from, to]).expanded(threshold);
    let mut contacts = BTreeMap::<String, f64>::new();
    let mut crossings = BTreeMap::<&str, Vec<f64>>::new();
    for triangle in &mesh.triangles {
        let solid = mesh.faces[triangle.face as usize].solid.as_str();
        let vertices = triangle.vertices();
        if let Some(z) =
            crate::stock_sim::vertical_ray_hit(vertices[0], vertices[1], vertices[2], from.x, from.y)
        {
            crossings.entry(solid).or_default().push(z);
        }
        if !swept.intersects(&triangle.bounds) {
            continue;
        }
        let end = contacts.get(solid).copied().unwrap_or(1.0);
        if segment_triangle_distance(from, from.lerp(to, end), vertices) > threshold {
            continue;
        }
        let first = if triangle_distance_to_point(from, vertices) <= threshold {
            0.0
        } else {
            // Contact with a longer prefix remains true, including after the
            // tip exits a thin obstacle. Bisect the prefix, not point samples.
            let (mut lo, mut hi) = (0.0, end);
            for _ in 0..40 {
                let mid = (lo + hi) * 0.5;
                if segment_triangle_distance(from, from.lerp(to, mid), vertices) <= threshold {
                    hi = mid;
                } else {
                    lo = mid;
                }
            }
            hi
        };
        contacts.insert(solid.to_owned(), first);
    }
    for (solid, mut crossings) in crossings {
        crossings.sort_by(f64::total_cmp);
        crossings.dedup_by(|a, b| (*a - *b).abs() <= eps);
        let below = crossings.partition_point(|z| *z < from.z - eps);
        let above = crossings.len() - crossings.partition_point(|z| *z <= from.z + eps);
        if below % 2 == 1 && above % 2 == 1 {
            contacts.insert(solid.to_owned(), 0.0);
        }
    }
    contacts
}

