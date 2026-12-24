//! A common part thin enough to lose planar fragments can be arranged at
//! a larger scale. Admit the retry only when the original trimmed boundary
//! certifies the common part as the clip of a convex polyhedron by one plane.

use super::{
    boolean_operation_with_diagnostics, clip_polygon, closed_single_shell, face_count, face_polygons,
    vector_area, BooleanOperation, BooleanOptions, BrepSolid, Vec3, BELOW_TOLERANCE_BAND, SLIVER_ANSWER_FACES,
};
use crate::fragment::{FaceFragmentRecord, FragmentCoedge, FragmentEdgeSource, FragmentLoop};
use crate::{AffineTransform, FaceRecord, ImprintResultRecord, Vec2};

type Plane = (Vec3, Vec3);

struct Clip<'a> {
    planes: Vec<Plane>,
    cut: Plane,
    cap: &'a FaceRecord,
    sides: Vec<(&'a FaceRecord, Vec<Vec3>)>,
    volume: f64,
    area: f64,
    volume_band: f64,
    area_band: f64,
    position_band: f64,
}

impl Clip<'_> {
    fn accepts(&self, body: &BrepSolid) -> bool {
        closed_single_shell(body)
            && body.edges.iter().all(|edge| straight(&edge.curve))
            && body.shells[0].faces.iter().all(|face| face.surface.is_affine() == Ok(true))
            && body.vertices.iter().all(|vertex| {
                self.planes.iter().all(|&(origin, normal)| {
                    vertex.point.sub(origin).dot(normal) <= self.position_band
                })
            })
            && crate::solid_mass_properties(body).is_ok_and(|properties| {
                (properties.volume - self.volume).abs() <= self.volume_band
                    && (properties.surface_area - self.area).abs() <= self.area_band
            })
            && body.validate().is_empty()
    }
}

/// Use the carrier's normal even when the trim is a very narrow polygon.
/// The trim's signed area determines which way the normal points.
pub(super) fn support_plane(face: &FaceRecord, polygon: &[Vec3], roundoff: f64) -> Option<Plane> {
    let (origin, normal) = crate::feature_scale::plane_of(&face.surface).ok()??;
    if polygon.iter().any(|point| point.sub(origin).dot(normal).abs() > roundoff) {
        return None;
    }
    let signed_area = vector_area(polygon, *polygon.first()?).dot(normal);
    (signed_area.abs() > roundoff * roundoff).then_some((origin, normal.scale(signed_area.signum())))
}

pub(super) fn straight(curve: &crate::NurbsCurve) -> bool {
    curve.degree == 1 && curve.control_points.len() == 2
        && curve.control_points.iter().all(|point| point.w.is_finite() && point.w > 0.0)
}

/// The only face of `boundary` whose plane crosses the interior of `convex`.
/// A convex, hole-free trim on that face must contain the entire section.
fn cutting_face<'a>(
    boundary: &'a BrepSolid,
    polygons: &'a [Vec<Vec3>],
    convex: &BrepSolid,
    roundoff: f64,
) -> Option<(Plane, &'a FaceRecord, &'a [Vec3])> {
    let mut polygons = polygons;
    let mut cut = None;
    for face in &boundary.shells[0].faces {
        let (loops, rest) = polygons.split_at_checked(face.loops.len())?;
        polygons = rest;
        let (origin, normal) = crate::feature_scale::plane_of(&face.surface).ok()??;
        if loops.iter().flatten().any(|point| point.sub(origin).dot(normal).abs() > roundoff) {
            return None;
        }
        let sides = convex.vertices.iter().map(|vertex| vertex.point.sub(origin).dot(normal));
        let (low, high) = sides.fold((f64::INFINITY, f64::NEG_INFINITY), |(low, high), side| {
            (low.min(side), high.max(side))
        });
        if low < -roundoff && high > roundoff {
            let [polygon] = loops else { return None };
            if cut.is_some() {
                return None;
            }
            cut = Some((support_plane(face, polygon, roundoff)?, face, polygon.as_slice()));
        }
    }
    cut
}

fn clip_certificate<'a>(
    convex: &'a BrepSolid,
    convex_polygons: &[Vec<Vec3>],
    boundary: &'a BrepSolid,
    boundary_polygons: &'a [Vec<Vec3>],
    roundoff: f64,
    scale: f64,
) -> Option<Clip<'a>> {
    let ((origin, normal), cap, rim) = cutting_face(boundary, boundary_polygons, convex, roundoff)?;
    let faces = &convex.shells[0].faces;
    if faces.iter().any(|face| face.loops.len() != 1) {
        return None;
    }
    let mut planes = faces.iter().zip(convex_polygons)
        .map(|(face, polygon)| support_plane(face, polygon, roundoff)).collect::<Option<Vec<_>>>()?;
    if planes.iter().any(|&(point, outward)| {
        convex.vertices.iter().any(|vertex| vertex.point.sub(point).dot(outward) > roundoff)
    }) {
        return None;
    }
    // A convex trim is the intersection of these edge half-planes. Verify
    // its own vertices and the vertices of the clipped section against them.
    let inward = rim.iter().zip(rim.iter().cycle().skip(1)).map(|(&a, &b)| {
        Some((a, normal.cross(b.sub(a)).normalized().ok()?))
    }).collect::<Option<Vec<_>>>()?;
    let on_trim = |point: Vec3| {
        inward.iter().all(|&(a, inward)| point.sub(a).dot(inward) >= -roundoff)
    };
    if !rim.iter().copied().all(on_trim) {
        return None;
    }
    let mut volume = 0.0;
    let mut area = 0.0;
    let mut largest_face = 0.0_f64;
    let mut area_vector = Vec3::default();
    let mut sides = Vec::new();
    for (source, polygon) in faces.iter().zip(convex_polygons) {
        let face = clip_polygon(polygon, origin, normal.scale(-1.0));
        if face.len() < 3 {
            continue;
        }
        if face.iter().any(|&point| point.sub(origin).dot(normal).abs() <= roundoff && !on_trim(point)) {
            return None;
        }
        let vector = vector_area(&face, origin);
        let face_area = vector.length();
        // The cap contributes zero to the volume about its own plane.
        volume += face[0].sub(origin).dot(vector) / 3.0;
        area += face_area;
        largest_face = largest_face.max(face_area);
        area_vector = area_vector.add(vector);
        sides.push((source, face));
    }
    // The area vectors of a closed boundary sum to zero.
    let cap_area = area_vector.length();
    area += cap_area;
    largest_face = largest_face.max(cap_area);
    let volume_band = (16.0 * roundoff * area).max(volume * 1e-9);
    if volume <= 4.0 * volume_band || volume > BELOW_TOLERANCE_BAND * largest_face {
        return None;
    }
    planes.push((origin, normal));
    Some(Clip {
        planes, cut: (origin, normal), cap, sides, volume, area, volume_band,
        area_band: (32.0 * roundoff * scale * convex_polygons.len() as f64).max(area * 1e-9),
        position_band: 8.0 * roundoff,
    })
}

/// The section polygon is the shared boundary of the clipped sides and the
/// cutting plane. Keep its vertices even when an original side subdivides a
/// straight part of the rim.
fn cap_polygon(clip: &Clip<'_>) -> Option<Vec<Vec3>> {
    let (origin, normal) = clip.cut;
    let mut points: Vec<Vec3> = Vec::new();
    for &point in clip.sides.iter().flat_map(|(_, points)| points) {
        let distance = point.sub(origin).dot(normal);
        if distance.abs() > clip.position_band / 8.0 {
            continue;
        }
        if points.iter().all(|p| p.sub(point).length() > clip.position_band / 8.0) {
            points.push(point);
        }
    }
    if points.len() < 3 {
        return None;
    }
    let centre = points.iter().fold(Vec3::default(), |sum, p| sum.add(*p)).scale(1.0 / points.len() as f64);
    let u = normal.perpendicular().ok()?;
    let v = normal.cross(u);
    let angle = |p: Vec3| p.sub(centre).dot(v).atan2(p.sub(centre).dot(u));
    points.sort_by(|a, b| angle(*a).total_cmp(&angle(*b)));
    Some(points)
}

/// Assemble the already clipped polygons if the full arrangement still drops
/// an edge. The rings and their source planar carriers determine the result;
/// scaling keeps the assembly weld below the length of the short edges.
fn assemble_clip(clip: &Clip<'_>, convex: &BrepSolid, boundary: &BrepSolid) -> Option<BrepSolid> {
    let (origin, _) = clip.cut;
    let cap = cap_polygon(clip)?;
    let rings = || clip.sides.iter().map(|(face, points)| (*face, points.as_slice(), 0))
        .chain(std::iter::once((clip.cap, cap.as_slice(), 1)));
    let body = assemble_rings(convex, boundary, origin, clip.position_band, rings())?;
    clip.accepts(&body).then_some(body)
}

/// Assemble oriented polygons on their original carriers. Only the assembly
/// frame is enlarged to keep short edge identities clear of the weld floor.
pub(super) fn assemble_rings<'a>(
    convex: &BrepSolid,
    boundary: &BrepSolid,
    origin: Vec3,
    position_band: f64,
    rings: impl Iterator<Item = (&'a FaceRecord, &'a [Vec3], u8)> + Clone,
) -> Option<BrepSolid> {
    let shortest = rings.clone().flat_map(|(_, ring, _)| ring.iter().zip(ring.iter().cycle().skip(1)))
        .map(|(a, b)| a.sub(*b).length())
        .filter(|length| *length > position_band / 8.0)
        .fold(f64::INFINITY, f64::min);
    let factor = (4.0 * crate::tolerance::COMMIT_WELD_FLOOR / shortest).max(1.0);
    if !factor.is_finite() || factor > 1e6 {
        return None;
    }
    let map = |scale, offset: Vec3| AffineTransform::new([
        scale, 0.0, 0.0, offset.x,
        0.0, scale, 0.0, offset.y,
        0.0, 0.0, scale, offset.z,
        0.0, 0.0, 0.0, 1.0,
    ]).ok();
    let forward = map(factor, origin.scale(-factor))?;
    let backward = map(1.0 / factor, origin)?;
    let mut fragments = Vec::new();
    for (source, ring, operand) in rings {
        let surface = crate::transform_topology::transform_surface(&source.surface, forward).ok()?;
        let mut vertices = ring.to_vec();
        let close = |a: Vec3, b: Vec3| a.sub(b).length() <= position_band / 8.0;
        vertices.dedup_by(|a, b| close(*a, *b));
        if close(*vertices.first()?, *vertices.last()?) {
            vertices.pop();
        }
        if vertices.len() < 3 {
            return None;
        }
        let (_, carrier_normal) = crate::feature_scale::plane_of(&source.surface).ok()??;
        let sense = vector_area(&vertices, vertices[0]).dot(carrier_normal) > 0.0;
        let points = vertices.iter().map(|&point| forward.point(point)).collect::<Vec<_>>();
        let uv = points.iter().map(|&point| {
            let foot = crate::project_point_to_surface(&surface, point).ok()?;
            (foot.distance <= position_band * factor).then_some(Vec2 { x: foot.u, y: foot.v })
        }).collect::<Option<Vec<_>>>()?;
        let mut coedges = Vec::new();
        for i in 0..points.len() {
            let j = (i + 1) % points.len();
            let curve = crate::make_line(points[i], points[j]).ok()?;
            let pcurve = crate::curve::parameter_line(uv[i].x, uv[i].y, uv[j].x, uv[j].y).ok()?;
            coedges.push(FragmentCoedge {
                source: FragmentEdgeSource::Derived {
                    curve, t0: 0.0, t1: 1.0, start: points[i], end: points[j],
                },
                forward: true,
                pcurve,
            });
        }
        let centre = points.iter().fold(Vec3::default(), |sum, point| sum.add(*point)).scale(1.0 / points.len() as f64);
        let foot = crate::project_point_to_surface(&surface, centre).ok()?;
        fragments.push(FaceFragmentRecord {
            operand,
            source_face_id: source.id,
            surface,
            same_sense: sense,
            loops: vec![FragmentLoop { coedges }],
            test_point: centre,
            test_uv: Vec2 { x: foot.u, y: foot.v },
            extra_test_points: Vec::new(),
            order: None,
        });
    }
    let solids = [(0, convex), (1, boundary)].into_iter().collect();
    let body = super::assemble_fragments(fragments, &solids, &ImprintResultRecord::default(), 1e-9).ok()?;
    let body = crate::transform_brep(&body, backward, false).ok()?;
    crate::accept_sound_against(&[convex, boundary], body, "planar sliver").ok()
}

pub(super) fn retry(
    first: &BrepSolid,
    second: &BrepSolid,
    options: &BooleanOptions,
    original: Option<&BrepSolid>,
) -> Option<BrepSolid> {
    if ![first, second].into_iter().all(|body| {
        face_count(body) <= SLIVER_ANSWER_FACES
            && body.cells.is_empty()
            && body.edges.iter().all(|edge| straight(&edge.curve))
            && closed_single_shell(body)
    }) || !super::closed_form::plain(options) {
        return None;
    }
    let scale = crate::solid_tolerance::solid_scale(first).max(crate::solid_tolerance::solid_scale(second)).max(1.0);
    let coordinate = [first, second].into_iter().flat_map(|body| &body.vertices)
        .fold(scale, |span, vertex| span.max(vertex.point.length()));
    let roundoff = 128.0 * f64::EPSILON * coordinate;
    let a = face_polygons(first, scale)?;
    let b = face_polygons(second, scale)?;
    let (clip, convex, boundary) = clip_certificate(first, &a, second, &b, roundoff, scale)
        .map(|clip| (clip, first, second))
        .or_else(|| clip_certificate(second, &b, first, &a, roundoff, scale).map(|clip| (clip, second, first)))?;
    if original.is_some_and(|body| clip.accepts(body))
        || [first, second].into_iter().any(|body| !body.validate().is_empty())
    {
        return None;
    }
    for factor in [16.0, 128.0, 1024.0] {
        let scaled = |solid| crate::rescale::scale_operand(solid, factor, "planar sliver").ok();
        let (Some(a), Some(b)) = (scaled(first), scaled(second)) else { continue };
        let Ok(outcome) = boolean_operation_with_diagnostics(&a, &b, BooleanOperation::Intersect, options) else {
            continue;
        };
        let Ok(body) = crate::rescale::scale_operand(&outcome.value, 1.0 / factor, "planar sliver") else {
            continue;
        };
        if clip.accepts(&body) {
            if crate::debug_flag!("BREP_DEBUG_BOOL") {
                eprintln!("boolean.planar_sliver: {factor:.0}x working scale, certified volume {:.12e}", clip.volume);
            }
            return Some(body);
        }
    }
    let body = assemble_clip(&clip, convex, boundary)?;
    if crate::debug_flag!("BREP_DEBUG_BOOL") {
        eprintln!("boolean.planar_sliver: assembled certified planar clip, volume {:.12e}", clip.volume);
    }
    Some(body)
}

