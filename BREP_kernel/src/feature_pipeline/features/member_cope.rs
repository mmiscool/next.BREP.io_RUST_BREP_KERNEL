//! Transient clearance cutters for a Structural member's explicit profile cope.
use crate::feature_pipeline::features::common;
use crate::feature_pipeline::FeatureContext;
use crate::{BrepSolid, NurbsCurve, Vec3};

const POSITION_TOLERANCE: f64 = 1e-7;
const DIRECTION_TOLERANCE: f64 = 1e-9;

pub(super) fn from_face(
    ctx: &FeatureContext,
    name: &str,
    depth: f64,
    clearance: f64,
) -> Result<BrepSolid, String> {
    let face = ctx
        .scene
        .resolve_face(name)
        .ok_or_else(|| format!("missing cope profile face {name}"))?;
    let curves = crate::with_registered_solid_str(face.handle, |source| {
        let record = source
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|record| record.id == face.face_id)
            .ok_or("missing cope profile face")?;
        if !record.surface.is_affine()? {
            return Err("choose a planar cope profile face".into());
        }
        let [boundary] = record.loops.as_slice() else {
            return Err("a cope profile face must have one outer loop without holes".into());
        };
        // Keep a full circular coedge intact for the exact arc recognizer.
        let mut curves = Vec::with_capacity(boundary.coedges.len());
        for coedge in &boundary.coedges {
            let edge = source
                .edges
                .iter()
                .find(|edge| edge.id == coedge.edge_id)
                .ok_or("missing cope profile edge")?;
            if !edge.degenerate {
                let curve = common::trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
                curves.push(if coedge.forward { curve } else { curve.reversed()? });
            }
        }
        Ok(curves)
    })?;
    let frame = common::face_frame(face)?;
    let starts = closed_starts(&curves)?;
    let normal = frame.z_axis;
    if starts.iter().any(|point| {
        let distance = point.sub(frame.origin).dot(normal).abs();
        !distance.is_finite() || distance > POSITION_TOLERANCE
    }) {
        return Err("the cope profile boundary must lie on the selected face".into());
    }
    let (tool, area) = if curves
        .iter()
        .all(|curve| curve.degree == 1 && curve.control_points.len() == 2)
    {
        let (outline, area) = rectangle(&starts, normal, clearance)?;
        let tool = crate::extrude_profile_with_holes(&outline, &[], normal, depth)
            .map_err(|error| error.to_string())?;
        (tool, area)
    } else {
        let (centre, radius) = circle(&curves, normal)?;
        let radius = radius + clearance;
        let tool =
            crate::make_cylinder_brep(centre, normal.scale(depth.signum()), radius, depth.abs())?;
        (tool, std::f64::consts::PI * radius * radius)
    };
    let expected = area * depth.abs();
    let measured = brep_topology::solid_mass_properties(&tool)?.volume.abs();
    if !expected.is_finite()
        || expected <= 0.
        || !measured.is_finite()
        || (measured - expected).abs() > 1e-7 * expected
        || tool.shells.len() != 1
        || !tool.validate().is_empty()
    {
        return Err("cope profile did not form a sound cutter of the expected volume".into());
    }
    Ok(tool)
}

fn closed_starts(curves: &[NurbsCurve]) -> Result<Vec<Vec3>, String> {
    let ends = curves
        .iter()
        .map(|curve| {
            let [start, end] = curve.domain()?;
            Ok([curve.evaluate(start)?, curve.evaluate(end)?])
        })
        .collect::<Result<Vec<_>, String>>()?;
    if ends.is_empty()
        || ends.iter().zip(ends.iter().cycle().skip(1)).any(|(a, b)| {
            let gap = a[1].sub(b[0]).length();
            !gap.is_finite() || gap > POSITION_TOLERANCE
        })
    {
        return Err("the cope profile boundary must close".into());
    }
    Ok(ends.into_iter().map(|[start, _]| start).collect())
}

fn rectangle(
    corners: &[Vec3],
    normal: Vec3,
    clearance: f64,
) -> Result<(Vec<NurbsCurve>, f64), String> {
    let [a, b, c, d] = corners else {
        return Err("choose a rectangular cope profile".into());
    };
    let horizontal = b.sub(*a);
    let vertical = d.sub(*a);
    let width = horizontal.length();
    let height = vertical.length();
    let x = horizontal.normalized()?;
    let v = vertical.normalized()?;
    if x.dot(v).abs() > DIRECTION_TOLERANCE
        || x.dot(normal).abs() > DIRECTION_TOLERANCE
        || v.dot(normal).abs() > DIRECTION_TOLERANCE
        || c.sub(*b).sub(vertical).length() > POSITION_TOLERANCE
    {
        return Err("choose a rectangular cope profile".into());
    }
    let y = normal.cross(x).normalized()?;
    let y = y.scale(y.dot(v).signum());
    let origin = a.sub(x.scale(clearance)).sub(y.scale(clearance));
    let width = width + 2. * clearance;
    let height = height + 2. * clearance;
    let corners = [
        origin,
        origin.add(x.scale(width)),
        origin.add(x.scale(width)).add(y.scale(height)),
        origin.add(y.scale(height)),
    ];
    let curves = (0..4)
        .map(|i| crate::make_line(corners[i], corners[(i + 1) % 4]))
        .collect::<Result<Vec<_>, _>>()?;
    Ok((curves, width * height))
}

fn circle(curves: &[NurbsCurve], normal: Vec3) -> Result<(Vec3, f64), String> {
    let arcs = curves
        .iter()
        .map(crate::step::recognize_circular_arc)
        .collect::<Option<Vec<_>>>()
        .ok_or("choose a rectangle or a certified circular cope profile")?;
    let (first, rest) = arcs.split_first().ok_or("empty cope profile")?;
    let sweep = arcs.iter().map(|arc| arc.sweep).sum::<f64>();
    if first.axis.cross(normal).length() > DIRECTION_TOLERANCE
        || (sweep - std::f64::consts::TAU).abs() > 1e-8
        || rest.iter().any(|arc| {
            arc.axis.dot(first.axis) <= 0.
                || arc.axis.cross(first.axis).length() > DIRECTION_TOLERANCE
                || arc.center.sub(first.center).length() > POSITION_TOLERANCE
                || (arc.radius - first.radius).abs() > POSITION_TOLERANCE
        })
    {
        return Err("the cope profile rim must form one full circle".into());
    }
    Ok((first.center, first.radius))
}
