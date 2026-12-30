//! Profile cutters and linked compound end copes for straight stock.
use crate::feature_pipeline::features::common::{self, WallNames};
use crate::feature_pipeline::features::{frame_sides, weld_names};
use crate::feature_pipeline::FeatureContext;
use crate::{BrepSolid, NurbsCurve, Vec3};

const POSITION_TOLERANCE: f64 = 1e-7;
const DIRECTION_TOLERANCE: f64 = 1e-9;

pub(super) fn compound(
    ctx: &FeatureContext,
    mut blank: BrepSolid,
    tools: &[String],
    names: &[String; 2],
    end: usize,
    end_hits: impl Fn(&BrepSolid) -> Result<[bool; 2], String>,
) -> Result<BrepSolid, String> {
    let mut removed = Vec::with_capacity(2);
    let mut reaches_end = [false; 2];
    let mut before = brep_topology::solid_mass_properties(&blank)?.volume.abs();
    for (index, (tool, name)) in tools.iter().zip(names).enumerate() {
        let handle = ctx.scene.resolve_solid(tool)
            .ok_or_else(|| format!("cope neighbour '{name}' has no linked body"))?;
        let mut cutter = crate::registered_solid_clone(handle)?;
        frame_sides::name_cope(&mut cutter, &ctx.id);
        let cut = common::intersect_solid(blank.clone(), cutter.clone())
            .map_err(|reason| format!("cope neighbour '{name}' does not meet the remaining blank: {reason}"))?;
        let volume = brep_topology::solid_mass_properties(&cut)?.volume.abs();
        if !volume.is_finite() || volume <= 1e-9 || volume >= before {
            return Err(format!("cope neighbour '{name}' must remove a positive part of the remaining blank"));
        }
        let hits = end_hits(&cut)?;
        if hits[1 - end] {
            return Err(format!("cope neighbour '{name}' reaches the opposite end"));
        }
        reaches_end[index] = hits[end];
        blank = common::subtract_solid(blank, cutter)
            .map_err(|reason| format!("cope neighbour '{name}' could not cut the blank: {reason}"))?;
        let after = brep_topology::solid_mass_properties(&blank)?.volume.abs();
        if blank.shells.len() != 1 || !blank.validate().is_empty() || !after.is_finite()
            || after <= 0.0 || (before - after - volume).abs() > before * 1e-7
        {
            return Err(format!("cope neighbour '{name}' did not leave one sound member of the expected volume"));
        }
        before = after;
        removed.push(cut);
    }
    if reaches_end != [true, true] {
        let [a, b] = names;
        if reaches_end == [false, false] {
            return Err(format!("cope neighbours '{a}' and '{b}' do not reach the selected end"));
        }
        // A cut behind the original end is valid when it opens into the
        // other removal. An isolated pocket is not an end cope.
        let disconnected = || format!("cope neighbours '{a}' and '{b}' do not form a connected cut at the selected end");
        let opening = common::union_region_solids(removed).map_err(|_| disconnected())?;
        if opening.shells.len() != 1 || !opening.validate().is_empty() {
            return Err(disconnected());
        }
    }
    Ok(blank)
}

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
    let (curves, edges) = crate::with_registered_solid_str(face.handle, |source| {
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
        let mut edges = Vec::with_capacity(boundary.coedges.len());
        for coedge in &boundary.coedges {
            let edge = source
                .edges
                .iter()
                .find(|edge| edge.id == coedge.edge_id)
                .ok_or("missing cope profile edge")?;
            if !edge.degenerate {
                let curve = common::trimmed_curve(&edge.curve, edge.t0, edge.t1)?;
                curves.push(if coedge.forward { curve } else { curve.reversed()? });
                edges.push(edge.name.clone().unwrap_or_else(|| WallNames::unnamed_edge(edges.len())));
            }
        }
        Ok((curves, edges))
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
    // The cutter is the face swept: walls on the face's edges, ends under its name.
    let base = frame_sides::cope_base(&ctx.id);
    let ends = format!("{base}:{name}");
    let (tool, area) = if curves
        .iter()
        .all(|curve| curve.degree == 1 && curve.control_points.len() == 2)
    {
        let (outline, area) = rectangle(&starts, normal, clearance)?;
        let mut tool = crate::extrude_profile_with_holes(&outline, &[], normal, depth)
            .map_err(|error| error.to_string())?;
        frame_sides::Sides::plain(edges).name(&mut tool, &base, None, &ends);
        (tool, area)
    } else {
        let (centre, radius) = circle(&curves, normal)?;
        let radius = radius + clearance;
        let mut tool =
            crate::make_cylinder_brep(centre, normal.scale(depth.signum()), radius, depth.abs())?;
        let rim = edges.iter().min().ok_or("empty cope profile")?;
        weld_names::label_cylinder(&mut tool, centre, depth)?;
        frame_sides::Sides::plain(vec![rim.clone()]).name(&mut tool, &base, None, &ends);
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
