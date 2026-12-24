//! An area query's evidence that two nearby cap junctions are distinct.
//! Both junctions are exact transverse pierces of bounded cylinder seams.

use super::{is_empty_piece, plane_tools};
use crate::boolean::{boolean_operation, without_perturbation, BooleanOperation, BooleanOptions};
use crate::topology::EdgeRecord;
use crate::{AnalyticSurface, BrepSolid, FaceRecord, Vec3};

#[doc(hidden)]
#[derive(Clone, Copy, Debug)]
pub struct SectionPierces {
    hits: [Vec3; 2],
    band: f64,
}

impl SectionPierces {
    pub(crate) fn scaled(self, factor: f64) -> Self {
        Self { hits: self.hits.map(|point| point.scale(factor)), band: self.band * factor }
    }

    pub(crate) fn separate(self, a: Vec3, b: Vec3) -> bool {
        let [p, q] = self.hits;
        let near = |x: Vec3, y: Vec3| x.sub(y).length() <= self.band;
        (near(a, p) && near(b, q)) || (near(a, q) && near(b, p))
    }
}

#[doc(hidden)]
#[derive(Clone, Copy)]
pub struct SectionLensCylinder {
    pub origin: Vec3,
    pub axis: Vec3,
    pub radius: f64,
}

impl SectionLensCylinder {
    fn from_face(face: &FaceRecord, band: f64) -> Option<Self> {
        let AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. } = face.surface.analytic()? else {
            return None;
        };
        let [u0, u1] = face.surface.domain_u().ok()?;
        let [v0, v1] = face.surface.domain_v().ok()?;
        let (u, v) = (0.5 * (u0 + u1), 0.5 * (v0 + v1));
        let delta = face.surface.evaluate(u, v).ok()?.sub(frame.origin);
        let outward = delta.sub(frame.axis.scale(delta.dot(frame.axis))).normalized().ok()?;
        let sense = if face.same_sense { 1.0 } else { -1.0 };
        let oriented = face.surface.normal(u, v).ok()?.dot(outward) * sense;
        (*rho0 > band && (rho0 - rho1).abs() <= band && oriented >= 1.0 - 1e-9).then_some(Self {
            origin: frame.origin, axis: frame.axis, radius: *rho0,
        })
    }

    fn same_as(self, other: Self, band: f64) -> bool {
        self.axis.cross(other.axis).length() <= 1e-10
            && self.axis.cross(self.origin.sub(other.origin)).length() <= band
            && (self.radius - other.radius).abs() <= band
    }

    fn owns(self, point: Vec3, band: f64) -> bool {
        (self.axis.cross(point.sub(self.origin)).length() - self.radius).abs() <= band
    }
}

fn seam_pierce(
    edge: &EdgeRecord,
    faces: &[FaceRecord],
    origin: Vec3,
    unit: Vec3,
    band: f64,
) -> Option<(Vec3, SectionLensCylinder)> {
    if edge.degenerate || edge.curve.degree != 1 || edge.curve.control_points.len() != 2 {
        return None;
    }
    let mut owners = faces.iter().filter(|face| {
        face.loops[0].coedges.iter().any(|coedge| coedge.edge_id == edge.id)
    });
    let first = SectionLensCylinder::from_face(owners.next()?, band)?;
    let second = SectionLensCylinder::from_face(owners.next()?, band)?;
    if owners.next().is_some() || !first.same_as(second, band) {
        return None;
    }
    let a = edge.curve.evaluate(edge.t0).ok()?;
    let b = edge.curve.evaluate(edge.t1).ok()?;
    let span = b.sub(a);
    if span.cross(first.axis).length() > band
        || !first.owns(a, band) || !first.owns(b, band)
        || !second.owns(a, band) || !second.owns(b, band)
    {
        return None;
    }
    let (lo, hi) = (a.sub(origin).dot(unit), b.sub(origin).dot(unit));
    if !((lo < -band && hi > band) || (hi < -band && lo > band)) {
        return None;
    }
    let hit = a.add(span.scale(lo / (lo - hi)));
    (first.owns(hit, band) && second.owns(hit, band)).then_some((hit, first))
}

fn lens_supports(solid: &BrepSolid, origin: Vec3, unit: Vec3) -> Option<(SectionPierces, [SectionLensCylinder; 2], f64)> {
    let [shell] = solid.shells.as_slice() else { return None };
    if !solid.kind.is_solid() || solid.genus != 0 || shell.faces.len() != 4
        || solid.edges.len() != 6 || solid.vertices.len() != 4
        || solid.edges.iter().any(|edge| edge.degenerate)
        || !shell.faces.iter().all(|face| face.loops.len() == 1 && face.loops[0].coedges.len() == 3)
    {
        return None;
    }
    let band = crate::imprint::default_tolerance();
    let mut straight = solid.edges.iter().filter(|edge| edge.curve.degree == 1);
    let (a, first) = seam_pierce(straight.next()?, &shell.faces, origin, unit, band)?;
    let (b, second) = seam_pierce(straight.next()?, &shell.faces, origin, unit, band)?;
    if straight.next().is_some() || first.axis.dot(second.axis).abs() > 1e-10
        || a.sub(b).length() <= 8.0 * band
    {
        return None;
    }
    // Two near-tangent outward cylindrical walls bound the crossing lens.
    // The length here is the depth of their common part in the direction
    // perpendicular to both axes.
    let across = first.axis.cross(second.axis);
    let depth = first.radius + second.radius - first.origin.sub(second.origin).dot(across).abs();
    (depth > band).then_some((SectionPierces { hits: [a, b], band }, [first, second], depth))
}

fn prove(solid: &BrepSolid, origin: Vec3, unit: Vec3) -> Option<SectionPierces> {
    let (proof, [first, second], depth) = lens_supports(solid, origin, unit)?;
    (depth < 1e-4 * first.radius.min(second.radius) && solid.validate().is_empty()).then_some(proof)
}

fn hits_on_caps(solid: &BrepSolid, caps: &[usize], proof: SectionPierces) -> usize {
    let mut ids = Vec::new();
    for (index, face) in solid.shells.iter().flat_map(|shell| &shell.faces).enumerate() {
        if caps.contains(&index) {
            ids.extend(face.loops.iter().flat_map(|region| &region.coedges).map(|coedge| coedge.edge_id));
        }
    }
    proof.hits.iter().filter(|&&point| {
        solid.edges.iter().filter(|edge| ids.contains(&edge.id)).any(|edge| {
            [edge.t0, edge.t1].into_iter().any(|t| {
                edge.curve.evaluate(t).is_ok_and(|end| end.sub(point).length() <= proof.band)
            })
        })
    }).count()
}

fn verified_carriers(solid: &BrepSolid, origin: Vec3, cylinders: [SectionLensCylinder; 2], band: f64) -> Option<f64> {
    // The cap endpoints can carry the model tolerance from the split. The
    // carriers themselves must agree to round-off for an exact ellipse read.
    let carrier_band = cylinders.iter().map(|cylinder| {
        cylinder.radius.max(cylinder.origin.sub(origin).length())
    }).fold(1.0_f64, f64::max) * 512.0 * f64::EPSILON;
    let carrier_band = carrier_band.min(band);
    let source_shell = solid.shells.first()?;
    let mut source_counts = [0; 2];
    for face in &source_shell.faces {
        let side = SectionLensCylinder::from_face(face, carrier_band)?;
        let owner = cylinders.iter().position(|cylinder| side.same_as(*cylinder, carrier_band))?;
        source_counts[owner] += 1;
    }
    if source_counts != [2, 2] {
        return None;
    }
    Some(carrier_band)
}

/// Prove the source is the closed intersection of two outward cylinder
/// walls. Each wall is split by one seam. All four remaining edges pass
/// from one cylinder to the other, with no end cap or additional trim.
#[doc(hidden)]
pub fn source_section_lens(solid: &BrepSolid, origin: Vec3, unit: Vec3) -> Option<([SectionLensCylinder; 2], [Vec3; 2])> {
    let (proof, cylinders, _) = lens_supports(solid, origin, unit)?;
    let band = verified_carriers(solid, origin, cylinders, proof.band)?;
    let faces = &solid.shells.first()?.faces;
    for edge in solid.edges.iter().filter(|edge| edge.curve.degree != 1) {
        let mut owners = [0; 2];
        for face in faces.iter().filter(|face| face.loops[0].coedges.iter().any(|c| c.edge_id == edge.id)) {
            let side = SectionLensCylinder::from_face(face, band)?;
            owners[cylinders.iter().position(|c| side.same_as(*c, band))?] += 1;
        }
        if owners != [1, 1] {
            return None;
        }
    }
    solid.validate().is_empty().then_some((cylinders, proof.hits))
}

/// Evidence joining the four existing cap edges to the two exact carriers.
#[doc(hidden)]
pub struct CompleteSectionLens {
    pub cylinders: [SectionLensCylinder; 2],
    pub junctions: [Vec3; 2],
    pub samples: [(usize, Vec3); 4],
    pub band: f64,
}

/// Read one complete four-edge cap, with one proved seam crossing on each
/// cylinder and two junctions between cylinders. No imprint option is set.
#[doc(hidden)]
pub fn complete_section_lens(
    solid: &BrepSolid,
    origin: Vec3,
    unit: Vec3,
    cut: &BrepSolid,
    cap: usize,
) -> Option<CompleteSectionLens> {
    let (proof, cylinders, _) = lens_supports(solid, origin, unit)?;
    if !solid.validate().is_empty() || hits_on_caps(cut, &[cap], proof) != 2 {
        return None;
    }
    let carrier_band = verified_carriers(solid, origin, cylinders, proof.band)?;
    let faces: Vec<_> = cut.shells.iter().flat_map(|shell| &shell.faces).collect();
    let [region] = faces.get(cap)?.loops.as_slice() else { return None };
    let [a, b, c, d] = region.coedges.as_slice() else { return None };
    let read = |coedge: &crate::CoedgeRecord| {
        let id = coedge.edge_id;
        let mut sides = faces.iter().enumerate().filter(|(index, face)| *index != cap
            && face.loops.iter().flat_map(|region| &region.coedges).any(|use_| use_.edge_id == id));
        let side = SectionLensCylinder::from_face(sides.next()?.1, carrier_band)?;
        if sides.next().is_some() { return None; }
        let index = cylinders.iter().position(|cylinder| side.same_as(*cylinder, carrier_band))?;
        let edge = cut.edges.iter().find(|edge| edge.id == id && !edge.degenerate)?;
        let [start, end] = if coedge.forward { [edge.t0, edge.t1] } else { [edge.t1, edge.t0] };
        let start = edge.curve.evaluate(start).ok()?;
        let middle = edge.curve.evaluate(0.5 * (edge.t0 + edge.t1)).ok()?;
        let end = edge.curve.evaluate(end).ok()?;
        [start, middle, end].into_iter().all(|point| side.owns(point, proof.band)
            && point.sub(origin).dot(unit).abs() <= proof.band)
            .then_some((index, start, middle, end))
    };
    let arcs = [read(a)?, read(b)?, read(c)?, read(d)?];
    let mut seen = [false; 2];
    let mut junctions = Vec::with_capacity(2);
    for (i, &(cylinder, _, _, end)) in arcs.iter().enumerate() {
        let (next, start, _, _) = arcs[(i + 1) % arcs.len()];
        if end.sub(start).length() > proof.band { return None; }
        if cylinder == next {
            let seam = proof.hits.iter().position(|hit| hit.sub(end).length() <= proof.band)?;
            if seen[seam] { return None; }
            seen[seam] = true;
        } else {
            junctions.push(end);
        }
    }
    let [first, second] = junctions.as_slice() else { return None };
    seen.into_iter().all(|hit| hit).then_some(CompleteSectionLens {
        cylinders,
        junctions: [*first, *second],
        samples: arcs.map(|(cylinder, _, middle, _)| (cylinder, middle)),
        band: proof.band,
    })
}

/// Where proven cap loss can be read from a repaired cap or from the original
/// boundary's own section curves.
#[doc(hidden)]
pub enum SectionAreaCapRepair {
    Caps(BrepSolid, Vec<usize>),
    ReadFaceCurves,
}

/// Try a replacement cap only when the ordinary area cut omitted a genuine
/// seam pierce. The protected points are local to these exact Boolean cuts.
#[doc(hidden)]
pub fn repair_section_area_cap(
    solid: &BrepSolid,
    origin: Vec3,
    normal: Vec3,
    prior: &BrepSolid,
    prior_caps: &[usize],
) -> Option<SectionAreaCapRepair> {
    let unit = normal.normalized().ok()?;
    let proof = prove(solid, origin, unit)?;
    if hits_on_caps(prior, prior_caps, proof) != 1 {
        return None;
    }
    let tools = plane_tools(solid, origin, unit, 1.2).ok()?;
    let mut options = BooleanOptions::default();
    options.imprint.section_area_pierces = Some(proof);
    for tool in [&tools.0, &tools.1] {
        let Ok(cut) = without_perturbation(|| boolean_operation(solid, tool, BooleanOperation::Intersect, &options)) else {
            continue;
        };
        if is_empty_piece(&cut) {
            continue;
        }
        let faces = || cut.shells.iter().flat_map(|shell| &shell.faces);
        let caps: Vec<_> = faces().enumerate()
            .filter(|(_, face)| {
                face.surface.is_affine().unwrap_or(false)
                    && face.surface.control_points.iter().flatten().all(|control| {
                        control.point().is_ok_and(|point| point.sub(origin).dot(unit).abs() <= proof.band)
                    })
            })
            .map(|(index, _)| index)
            .collect();
        if let [cap] = caps.as_slice() {
            if faces().nth(*cap).is_some_and(|face| face.loops.len() == 1)
                && hits_on_caps(&cut, &caps, proof) == 2 && cut.validate().is_empty()
            {
                return Some(SectionAreaCapRepair::Caps(cut, caps));
            }
        }
    }
    Some(SectionAreaCapRepair::ReadFaceCurves)
}
