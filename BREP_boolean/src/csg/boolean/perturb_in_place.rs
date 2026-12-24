//! `BREP_PERTURB_ACCEPT_IN_PLACE` (default off): the perturbation ladder finds a body, and the
//! body is returned only where it stands on the operands as given.
//!
//! The ladder translates one operand by a few hundred to tens of thousands of `r` and builds the
//! boolean of the moved pair. Its gates compare that body with the operation of the true operands
//! by sampling and by volume, and neither sees a shift: a body translated 100 `r` along a rod's
//! axis reads the same volume and samples the same away from its ends. With the switch on, the
//! ladder's candidate must also lie on the true operands:
//!
//! - every vertex, [`EDGE_SAMPLES`] points inside every edge, and every node of each face's
//!   tessellation within `r` of a face of an operand as given, its trim included (the face nodes
//!   are what a moved seam or a sliver between vertices cannot hide from);
//! - one interior point of each face, classified against the other true operand, on the side the
//!   operation keeps (a wrong choice of pieces also lies on true faces): a face of the first
//!   operand is Out of the second in a union or a subtraction and In it in an intersection; a face
//!   of the second is Out of the first in a union, In it in a subtraction or an intersection; On
//!   (a face shared within `r`) passes;
//! - where the exact lane gives the true operands an inclusion-exclusion identity, the volume
//!   within `r` times its area of it.
//!
//! A candidate that misses, or one that cannot be measured (no resolution, a face that does not
//! tessellate or has no interior point to classify, a point the classifier cannot read, no volume
//! where there is an identity), is not returned and the ladder goes on to its
//! next rung, which is read the same way. A moved operand whose move does not change the answer (a
//! tool slid along a direction the result does not depend on) passes: its body stands exactly
//! where the true one does.
use crate::{BooleanOperation, BrepSolid, FaceRecord, PointClass, PolygonClass, SolidClassifier, Vec2, Vec3};

/// Points read inside each edge, besides its two vertices.
pub(super) const EDGE_SAMPLES: usize = 5;

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_PERTURB_ACCEPT_IN_PLACE", true)
}

/// Why `candidate` does not stand on `first` and `second` as given, or `None` when it does.
/// `expected` is the identity's volume for the operation of the true operands.
pub(super) fn off_place(
    first: &BrepSolid,
    second: &BrepSolid,
    operation: BooleanOperation,
    candidate: &BrepSolid,
    expected: Option<f64>,
) -> Option<String> {
    let Some(r) = brep_topology::Resolution::of(&[first, second]).map(|resolution| resolution.r) else {
        return Some("the operands have no resolution".into());
    };
    let (faces_a, faces_b) = (faces_of(first), faces_of(second));
    let on_a = |point: Vec3| faces_a.iter().any(|face| on_face(face, point, r));
    let on_b = |point: Vec3| faces_b.iter().any(|face| on_face(face, point, r));
    let on_operands = |point: Vec3| on_a(point) || on_b(point);
    // A face's mesh nodes follow chords along a curved rim, so some stand past the true trim by
    // the chord error (a cylinder less two crossing bores: 1640 of 30154 wall nodes, up to
    // 6.2e-5). Vertices and edge samples read the trims; nodes read only the carriers.
    let on_carriers = |point: Vec3| faces_a.iter().chain(&faces_b).any(|face| on_carrier(face, point, r));
    if let Some(vertex) = candidate.vertices.iter().find(|vertex| !on_operands(vertex.point)) {
        return Some(format!("vertex {} stands more than r = {r:.3e} off every face of the operands", vertex.id));
    }
    for edge in &candidate.edges {
        for index in 1..=EDGE_SAMPLES {
            let t = edge.t0 + (edge.t1 - edge.t0) * index as f64 / (EDGE_SAMPLES + 1) as f64;
            let Ok(point) = edge.curve.evaluate(t) else {
                return Some(format!("edge {} does not evaluate at {t}", edge.id));
            };
            if !on_operands(point) {
                return Some(format!("edge {} passes more than r = {r:.3e} off every face of the operands", edge.id));
            }
        }
    }
    let (Ok(inside_a), Ok(inside_b)) = (SolidClassifier::new(first, r), SolidClassifier::new(second, r)) else {
        return Some("the operands do not classify".into());
    };
    for face in candidate.shells.iter().flat_map(|shell| &shell.faces) {
        let Ok(mesh) = crate::tessellate_face(face, crate::TessellationOptions::default(), 0) else {
            return Some(format!("face {} does not tessellate", face.id));
        };
        let node = |index: u32| {
            let at = 3 * index as usize;
            Vec3::new(mesh.positions[at], mesh.positions[at + 1], mesh.positions[at + 2])
        };
        if (0..mesh.positions.len() as u32 / 3).any(|index| !on_carriers(node(index))) {
            return Some(format!("face {} passes more than r = {r:.3e} off every face of the operands", face.id));
        }
        // An interior point that stands on an operand inside its trim, so its origin reads true.
        let interior = || mesh.indices.chunks_exact(3).filter_map(|triangle| interior_point(face, [node(triangle[0]), node(triangle[1]), node(triangle[2])]));
        let Some(point) = interior().find(|&point| on_operands(point)).or_else(|| interior().next()) else {
            return Some(format!("face {} has no interior point to classify", face.id));
        };
        let (of_a, of_b) = (on_a(point), on_b(point));
        if of_a && of_b {
            continue;
        }
        let (other, keeps) = match (of_a, operation) {
            (true, BooleanOperation::Intersect) => (&inside_b, PointClass::In),
            (true, _) => (&inside_b, PointClass::Out),
            (false, BooleanOperation::Union) => (&inside_a, PointClass::Out),
            (false, _) => (&inside_a, PointClass::In),
        };
        match other.classify(point).map(|reading| reading.class) {
            Ok(class) if class == keeps || class == PointClass::On => {}
            Ok(class) => return Some(format!("face {} is {class:?} the other operand, where {operation:?} keeps {keeps:?}", face.id)),
            Err(error) => return Some(format!("face {} does not classify: {error}", face.id)),
        }
    }
    let expected = expected?;
    let Ok(properties) = crate::solid_mass_properties(candidate) else {
        return Some("the body has no volume".into());
    };
    let (volume, bar) = (properties.volume.abs(), r * properties.surface_area);
    if (volume - expected).abs() > bar {
        return Some(format!("volume {volume:.9} misses the identity {expected:.9} by more than r times its area, {bar:.3e}"));
    }
    None
}

pub(super) fn faces_of(solid: &BrepSolid) -> Vec<&FaceRecord> {
    solid.shells.iter().flat_map(|shell| &shell.faces).collect()
}

/// A point of `face` inside its trim, from a triangle of its tessellation: the centroid brought
/// back onto the carrier, or `None` when that lands on or outside the trim.
fn interior_point(face: &FaceRecord, corners: [Vec3; 3]) -> Option<Vec3> {
    let centroid = corners[0].add(corners[1]).add(corners[2]).scale(1.0 / 3.0);
    let foot = crate::project_point_to_surface(&face.surface, centroid).ok()?;
    let at = Vec2 { x: foot.u, y: foot.v };
    matches!(crate::parameter_point_in_face(face, at, 0.0), Ok(PolygonClass::Inside)).then_some(foot.point)
}

/// Whether `point` lies within `r` of `face`'s carrier, wherever its trim runs.
fn on_carrier(face: &FaceRecord, point: Vec3, r: f64) -> bool {
    crate::project_point_to_surface(&face.surface, point).is_ok_and(|foot| foot.distance <= r)
}

/// Whether `point` lies within `r` of `face`, its trim included: on the carrier within `r`, at
/// parameters inside the trim or on its boundary within the band `r` makes there.
pub(super) fn on_face(face: &FaceRecord, point: Vec3, r: f64) -> bool {
    let Ok(foot) = crate::project_point_to_surface(&face.surface, point) else { return false };
    if foot.distance > r {
        return false;
    }
    let band = brep_topology::classification::surface_uv_band(&face.surface, foot.u, foot.v, r);
    !matches!(crate::parameter_point_in_face(face, Vec2 { x: foot.u, y: foot.v }, band), Ok(PolygonClass::Outside) | Err(_))
}

