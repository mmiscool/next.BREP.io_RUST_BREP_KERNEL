//! Closed-root external V grooves between two straight, coaxial pipe ends.
use super::{common, fit, rigid_member};
use crate::feature_pipeline::features::{frame_sides::Sides, weld_names};
use crate::feature_pipeline::{EdgeRef, FeatureContext, FeatureResult, ScenePoint};
use crate::{AffineTransform, BrepSolid, Vec3};
use std::f64::consts::{FRAC_1_SQRT_2, TAU};

const TOLERANCE: f64 = 1e-6;
const BACKING_DEPTH: f64 = 0.001;

/// Exact root circle and start cross-section of a solved external V on pipe.
#[derive(Clone, Debug, serde::Serialize, serde::Deserialize)]
pub struct CircumferentialGroove {
    pub id: String,
    pub solids: [String; 2],
    pub faces: [String; 2],
    /// Nominal wall of each verified pipe before preparation, in support order.
    pub wall_thicknesses: [f64; 2],
    pub centre: Vec3,
    pub axis: Vec3,
    pub root: Vec3,
    pub toes: [Vec3; 2],
    pub normals: [Vec3; 2],
}

#[derive(Clone, Copy)]
struct Ring {
    edge: u64,
    centre: Vec3,
    radial: Vec3,
    radius: f64,
}

struct End {
    face: String,
    part: String,
    handle: u32,
    normal: Vec3,
    inner: Ring,
    outer: Ring,
    /// Straight backing available from the selected end to the far shoulder.
    length: f64,
    opposite_bevel: Option<String>,
}

pub(super) fn selected(ctx: &FeatureContext) -> bool {
    common::unique_reference_names(ctx.param("seam"))
        .iter()
        .any(|name| {
            ctx.scene.resolve_edge(name).is_some_and(|edge| {
                crate::with_registered_solid_str(edge.handle, |body| {
                    Ok(body.edges.iter().any(|record| {
                        record.id == edge.edge_id
                            && record.start_vertex_id == record.end_vertex_id
                            && record.curve.degree == 2
                    }))
                })
                .unwrap_or(false)
            })
        })
}

fn ring(body: &BrepSolid, edge: u64, normal: Vec3) -> Result<Ring, String> {
    let record = body
        .edges
        .iter()
        .find(|record| record.id == edge)
        .ok_or("Missing annular boundary")?;
    let curve = &record.curve;
    let knots = &curve.knots;
    let points = &curve.control_points;
    let [start, end] = curve.domain()?;
    if curve.degree != 2
        || points.len() != 9
        || knots.len() != 12
        || record.start_vertex_id != record.end_vertex_id
        || (record.t0.min(record.t1) - start).abs() > 1e-10
        || (record.t0.max(record.t1) - end).abs() > 1e-10
        || [3, 5, 7].iter().any(|&i| knots[i] != knots[i + 1])
        || !(start < knots[3] && knots[3] < knots[5] && knots[5] < knots[7] && knots[7] < end)
    {
        return Err("Each rim must be one complete circular edge".into());
    }
    let coords: Vec<_> = points
        .iter()
        .map(|pole| pole.point())
        .collect::<Result<_, _>>()?;
    let centre = coords[0].add(coords[4].sub(coords[0]).scale(0.5));
    let x = coords[0].sub(centre);
    let y = coords[2].sub(centre);
    let radius = x.length();
    let tolerance = TOLERANCE.max(radius * 1e-12);
    if radius <= tolerance
        || (y.length() - radius).abs() > tolerance
        || x.dot(y).abs() > tolerance * radius
        || x.dot(normal).abs() > tolerance
        || y.dot(normal).abs() > tolerance
    {
        return Err("The rim is not circular in its end face".into());
    }
    // Certify the four rational quarter-circle spans from their homogeneous
    // coefficients. A sampled near-circle cannot opt into this operation.
    let expected = [
        x,
        x.add(y),
        y,
        y.sub(x),
        x.scale(-1.0),
        x.add(y).scale(-1.0),
        y.scale(-1.0),
        x.sub(y),
        x,
    ];
    for (i, expected) in expected.into_iter().enumerate() {
        let weight = if i % 2 == 0 { 1.0 } else { FRAC_1_SQRT_2 };
        if (points[i].w / points[0].w - weight).abs() > 1e-10
            || coords[i].sub(centre).sub(expected).length() > tolerance
        {
            return Err("The rim does not have exact circular spans".into());
        }
    }
    Ok(Ring {
        edge,
        centre,
        radial: x.scale(1.0 / radius),
        radius,
    })
}

fn rim_edges(face: &crate::FaceRecord) -> Result<[u64; 2], String> {
    let (a, b) = match face.loops.as_slice() {
        [outer, inner] => match (outer.coedges.as_slice(), inner.coedges.as_slice()) {
            ([a], [b]) => (a, b),
            _ => return Err("Each rim must be one full circular edge".into()),
        },
        // Full revolutions can retain a meridian, used in both directions
        // between their two closed circular boundaries. A Boolean trim can
        // start this cycle at either a ring or the meridian.
        [loop_] => match loop_.coedges.as_slice() {
            [a, seam_out, b, seam_back]
                if seam_out.edge_id == seam_back.edge_id
                    && seam_out.forward != seam_back.forward =>
            {
                (a, b)
            }
            [seam_out, a, seam_back, b]
                if seam_out.edge_id == seam_back.edge_id
                    && seam_out.forward != seam_back.forward =>
            {
                (a, b)
            }
            _ => return Err("Select a flat annular end with two full circular rims".into()),
        },
        _ => return Err("Select a flat annular end with two full circular rims".into()),
    };
    Ok([a.edge_id, b.edge_id])
}

fn end_rings(body: &BrepSolid, face: &crate::FaceRecord) -> Result<(Vec3, Ring, Ring), String> {
    let [a, b] = rim_edges(face)?;
    let first_edge = body
        .edges
        .iter()
        .find(|edge| edge.id == a)
        .ok_or("Missing first rim")?;
    let point = first_edge.curve.evaluate(first_edge.t0)?;
    let (on, normal) =
        crate::fillet::face_plane_normal(face, point).map_err(|error| error.to_string())?;
    if !face.surface.control_points.iter().flatten().all(|pole| {
        pole.point()
            .is_ok_and(|value| value.sub(on).dot(normal).abs() <= TOLERANCE)
    }) {
        return Err("Select a flat pipe end".into());
    }
    let a = ring(body, a, normal)?;
    let b = ring(body, b, normal)?;
    if a.centre.sub(b.centre).length() > TOLERANCE || (a.radius - b.radius).abs() <= TOLERANCE {
        return Err("The pipe end needs two concentric rims with a positive wall".into());
    }
    Ok(if a.radius < b.radius {
        (normal, a, b)
    } else {
        (normal, b, a)
    })
}

fn on_revolution_span(
    rim: Ring,
    frame: &crate::RevolutionFrame,
    rho0: f64,
    rho1: f64,
    height: f64,
) -> bool {
    let relative = rim.centre.sub(frame.origin);
    let z = relative.dot(frame.axis);
    height.abs() > TOLERANCE
        && relative.cross(frame.axis).length() <= TOLERANCE
        && (height.min(0.) - TOLERANCE..=height.max(0.) + TOLERANCE).contains(&z)
        && ((rho0 + (rho1 - rho0) * (z / height)) - rim.radius).abs() <= TOLERANCE
}

fn opposite_shoulder(
    body: &BrepSolid,
    shell: &brep_topology::topology::ShellRecord,
    part: &str,
    prior: &str,
    normal: Vec3,
    land: Ring,
    end: Ring,
) -> Result<Ring, String> {
    let prefix = part
        .rsplit_once(':')
        .map_or("", |(path, _)| &part[..path.len() + 1]);
    let names = [0, 1].map(|part| weld_names::prepared_flank(prior, part));
    let mut matching = shell.faces.iter().filter(|side| {
        let name = side
            .name
            .as_deref()
            .and_then(|name| name.strip_prefix(prefix));
        name.is_some_and(|name| names.iter().any(|expected| name == expected))
    });
    let cone = matching
        .next()
        .filter(|_| matching.next().is_none())
        .ok_or_else(|| format!("{prior}: expected one verified opposite circular bevel"))?;
    let [a, b] = rim_edges(cone).map_err(|_| {
        format!("{prior}: the opposite bevel needs two complete circular boundaries")
    })?;
    let shoulder_edge = match (a == land.edge, b == land.edge) {
        (true, false) => b,
        (false, true) => a,
        _ => {
            return Err(format!(
                "{prior}: the opposite bevel must meet the far annular land"
            ))
        }
    };
    let shoulder = ring(body, shoulder_edge, normal)?;
    let span = shoulder.centre.sub(land.centre).dot(normal);
    let remaining = end.centre.sub(shoulder.centre).dot(normal);
    if span <= TOLERANCE
        || remaining <= TOLERANCE
        || (shoulder.radius - end.radius).abs() > TOLERANCE
        || shoulder.radius - land.radius <= TOLERANCE
    {
        return Err(format!(
            "{prior}: the opposite bevel does not leave straight pipe backing"
        ));
    }
    match cone.surface.analytic() {
        Some(crate::AnalyticSurface::RuledRevolution {
            frame,
            rho0,
            rho1,
            height,
        }) if frame.axis.cross(normal).length() <= 1e-9
            && on_revolution_span(land, frame, *rho0, *rho1, *height)
            && on_revolution_span(shoulder, frame, *rho0, *rho1, *height) =>
        {
            Ok(shoulder)
        }
        _ => Err(format!(
            "{prior}: the opposite bevel is not an exact coaxial frustum"
        )),
    }
}

fn resolve_end(ctx: &FeatureContext, name: &str) -> Result<End, String> {
    let resolved = ctx.scene.resolve_face_group(name);
    let [face] = resolved.as_slice() else {
        return Err("Select one pipe end face".into());
    };
    let part = ctx
        .scene
        .solids
        .iter()
        .filter(|(_, handle)| **handle == face.handle)
        .map(|(name, _)| name.clone())
        .min()
        .ok_or("Missing owning pipe")?;
    crate::with_registered_solid_str(face.handle, |body| {
        let [shell] = body.shells.as_slice() else {
            return Err("Expected one closed pipe shell".into());
        };
        let prior = match (
            shell.faces.len(),
            ctx.scene.weld_prepared.get(&part).map(Vec::as_slice),
        ) {
            (4, _) => None,
            (5, Some([prior])) if !prior.machined && prior.weld != ctx.id => {
                Some(prior.weld.as_str())
            }
            _ => {
                return Err(
                    "Use straight pipe stock with two complete cylindrical walls and flat ends"
                        .into(),
                )
            }
        };
        let joined = shell
            .faces
            .iter()
            .find(|candidate| candidate.id == face.face_id)
            .ok_or("Selected pipe face is no longer resident")?;
        let (normal, inner, outer) = end_rings(body, joined)?;
        let (opposite, (other_normal, other_inner, other_outer)) = shell
            .faces
            .iter()
            .filter(|other| other.id != joined.id)
            .find_map(|other| end_rings(body, other).ok().map(|rings| (other, rings)))
            .ok_or("Missing opposite pipe end")?;
        let span = inner.centre.sub(other_inner.centre);
        let length = span.dot(normal);
        if normal.dot(other_normal) > -1.0 + 1e-9
            || length <= TOLERANCE
            || span.sub(normal.scale(length)).length() > TOLERANCE
            || (inner.radius - other_inner.radius).abs() > TOLERANCE
            || prior.is_none() && (outer.radius - other_outer.radius).abs() > TOLERANCE
        {
            return Err("The pipe wall is offset, tapered or ends at a nonparallel face".into());
        }
        let far_outer = if let Some(prior) = prior {
            opposite_shoulder(body, shell, &part, prior, normal, other_outer, outer)?
        } else {
            other_outer
        };
        for (near, far, trimmed) in [
            (inner, other_inner, false),
            (outer, far_outer, prior.is_some()),
        ] {
            let has_edge = |side: &crate::FaceRecord, edge| {
                side.loops
                    .iter()
                    .flat_map(|loop_| &loop_.coedges)
                    .any(|coedge| coedge.edge_id == edge)
            };
            let side = shell
                .faces
                .iter()
                .find(|candidate| {
                    candidate.id != joined.id
                        && candidate.id != opposite.id
                        && has_edge(candidate, near.edge)
                        && has_edge(candidate, far.edge)
                })
                .ok_or("A complete cylindrical wall must back each rim")?;
            if prior.is_some()
                && !rim_edges(side)
                    .is_ok_and(|edges| edges.contains(&near.edge) && edges.contains(&far.edge))
            {
                return Err("A prepared pipe wall must have two complete circular rims".into());
            }
            match side.surface.analytic() {
                Some(crate::AnalyticSurface::RuledRevolution {
                    frame,
                    rho0,
                    rho1,
                    height,
                }) if (rho0 - near.radius).abs() <= TOLERANCE
                    && (rho1 - near.radius).abs() <= TOLERANCE
                    && frame.axis.cross(normal).length() <= 1e-9
                    && frame.origin.sub(near.centre).cross(normal).length() <= TOLERANCE
                    // The trimmed outer wall can retain the original carrier.
                    && (trimmed || (height.abs() - length).abs() <= TOLERANCE)
                    && (prior.is_none()
                        || on_revolution_span(near, frame, *rho0, *rho1, *height)
                            && on_revolution_span(far, frame, *rho0, *rho1, *height)) => {}
                _ => return Err("A pipe wall is not a complete coaxial cylinder".into()),
            }
        }
        Ok(End {
            face: name.to_owned(),
            part,
            handle: face.handle,
            normal,
            inner,
            outer,
            length: if prior.is_some() {
                outer.centre.sub(far_outer.centre).dot(normal)
            } else {
                length
            },
            opposite_bevel: prior.map(str::to_owned),
        })
    })
}

fn revolved(points: &[[f64; 2]], side_names: &[Option<String>]) -> Result<BrepSolid, String> {
    let point = |[r, z]: [f64; 2]| Vec3::new(r, 0.0, z);
    let curves = points
        .iter()
        .zip(points.iter().cycle().skip(1))
        .map(|(&a, &b)| crate::make_line(point(a), point(b)))
        .collect::<Result<Vec<_>, _>>()?;
    crate::revolve_profile_brep_named(&curves, Vec3::ZERO, Vec3::Z, TAU, side_names, &[])
}

fn measure(body: &BrepSolid, context: &str) -> Result<f64, String> {
    if body.shells.len() != 1 || !body.validate().is_empty() {
        return Err(format!("{context}: expected one valid closed shell"));
    }
    Ok(crate::solid_signed_volume(body)?.abs())
}

fn close_volume(measured: f64, expected: f64) -> bool {
    measured.is_finite() && (measured - expected).abs() <= (expected * 2e-7).max(1e-7)
}

pub(super) fn build(
    ctx: &FeatureContext,
    angle: f64,
    land: f64,
    generate: bool,
    colour: &str,
) -> Result<FeatureResult, String> {
    let names = common::unique_reference_names(ctx.param("seam"));
    let mut faces = Vec::new();
    let mut edges: Vec<(&str, EdgeRef)> = Vec::new();
    for name in &names {
        if !ctx.scene.resolve_face_group(name).is_empty() {
            faces.push(name.as_str());
        } else if let Some(edge) = ctx.scene.resolve_edge(name) {
            edges.push((name.as_str(), edge));
        } else {
            return Err(format!("{name}: reference is no longer resident"));
        }
    }
    let ([first, second], [(rim_name, picked)]) = (faces.as_slice(), edges.as_slice()) else {
        return Err(
            "A circumferential groove needs two annular pipe ends and one outer rim".into(),
        );
    };
    let ends = [
        resolve_end(ctx, first).map_err(|error| format!("{first}: {error}"))?,
        resolve_end(ctx, second).map_err(|error| format!("{second}: {error}"))?,
    ];
    let [a, b] = &ends;
    if a.handle == b.handle || a.normal.dot(b.normal) > -1.0 + 1e-9 {
        return Err(format!(
            "{first} and {second}: select two opposed pipe ends on distinct parts"
        ));
    }
    let displacement = b.outer.centre.sub(a.outer.centre);
    if displacement.cross(a.normal).length() > TOLERANCE {
        return Err(format!("{first} and {second}: pipe ends are not coaxial"));
    }
    if displacement.dot(a.normal).abs() > TOLERANCE {
        return Err(format!(
            "{first} and {second}: pipe ends need a closed root joint with no gap or overlap"
        ));
    }
    if (a.inner.radius - b.inner.radius).abs() > TOLERANCE
        || (a.outer.radius - b.outer.radius).abs() > TOLERANCE
    {
        return Err(format!(
            "{first} and {second}: pipe ends need the same bore and outside diameter"
        ));
    }
    let rim = ends
        .iter()
        .find(|end| end.handle == picked.handle && end.outer.edge == picked.edge_id)
        .ok_or_else(|| format!("{rim_name}: pick an outer rim of one of the two pipe ends"))?;
    let root = a.inner.radius + land;
    let outer = a.outer.radius;
    let depth = outer - root;
    if land <= TOLERANCE || depth <= TOLERANCE {
        return Err(format!(
            "{first}: the root land must be positive and leave a groove in the pipe wall"
        ));
    }
    let slope = (angle / 2.0).tan();
    let width = depth * slope;
    for end in &ends {
        if end.length < width + BACKING_DEPTH + TOLERANCE {
            if let Some(prior) = &end.opposite_bevel {
                return Err(format!(
                    "{}: {} and {prior} would meet or leave insufficient straight backing",
                    end.face, ctx.id
                ));
            }
            return Err(format!(
                "{}: not enough pipe length to back the bevel",
                end.face
            ));
        }
        if let Some(prior) = ctx.scene.context_member(&end.part).filter(|prior| {
            prior.weld != ctx.id && end.opposite_bevel.as_deref() != Some(prior.weld.as_str())
        }) {
            return Err(format!(
                "{}: already prepared by {}; circumferential preparations need nominal pipe stock",
                end.part, prior.weld
            ));
        }
        if ctx.scene.owning_component(&end.part).is_some()
            && rigid_member(ctx.scene, &end.part).is_none()
        {
            return Err(format!(
                "{}: use a rigid top-level occurrence for a circumferential preparation",
                end.part
            ));
        }
    }

    let x = rim.outer.radial;
    let z = a.normal;
    let x = x.sub(z.scale(x.dot(z))).normalized()?;
    let y = z.cross(x);
    let origin = a.outer.centre;
    let world = AffineTransform::new([
        x.x, y.x, z.x, origin.x, x.y, y.y, z.y, origin.y, x.z, y.z, z.z, origin.z, 0.0, 0.0, 0.0,
        1.0,
    ])?;
    let local = world.rigid_inverse()?;
    // Axial triangle area × centroid circumference. Each side removes half.
    let expected = depth * width * TAU * (root + 2.0 * depth / 3.0);
    let margin = depth + 1.0;
    let mut parts = Vec::new();
    for (side, end) in ends.iter().enumerate() {
        let direction = if side == 0 { -1.0 } else { 1.0 };
        let source = crate::registered_solid_clone(end.handle)?;
        let body = crate::transform_brep(&source, local, false)?;
        let before = measure(&body, &end.part)?;
        let cutter = revolved(
            &[
                [root, 0.0],
                [outer + margin, direction * (depth + margin) * slope],
                [outer + margin, -direction * margin],
                [root, -direction * margin],
            ],
            &[
                Some(weld_names::prepared_flank(&ctx.id, side)),
                None,
                None,
                None,
            ],
        )?;
        let prepared = common::subtract_solid(body, cutter)
            .map_err(|error| format!("{}: could not cut the circular bevel: {error}", end.part))?;
        let removed = before - measure(&prepared, &end.part)?;
        if !close_volume(removed, expected / 2.0) {
            return Err(format!(
                "{}: bevel removed {removed}, expected {}",
                end.part,
                expected / 2.0
            ));
        }
        let slab = revolved(
            &[
                [root, 0.0],
                [outer, direction * width],
                [outer, direction * (width + BACKING_DEPTH)],
                [root, direction * BACKING_DEPTH],
            ],
            &[],
        )?;
        fit::backed(&slab, &prepared)?.map_err(|error| {
            format!(
                "{}: the whole circular flank needs backing: {error}",
                end.part
            )
        })?;
        parts.push((end, prepared));
    }

    let seam = crate::make_circle(origin, a.normal, root)?;
    let bead = if generate {
        let mut bead = revolved(
            &[[root, 0.0], [outer, -width], [outer, width]],
            &weld_names::revolved_labels(3).0,
        )?;
        let sides = ["Flank1", "Cap", "Flank2"].map(str::to_string).to_vec();
        weld_names::name_bead(&mut bead, &ctx.id, &Sides::plain(sides), None);
        let volume = measure(&bead, &ctx.id)?;
        if !close_volume(volume, expected) {
            return Err(format!(
                "{}: circular fill measures {volume}, expected {expected}",
                ctx.id
            ));
        }
        for (end, prepared) in &parts {
            let common = fit::common_volume(&bead, prepared).map_err(|error| {
                format!(
                    "{}: could not check circular fill clearance: {error}",
                    end.part
                )
            })?;
            if common > 1e-9 {
                return Err(format!(
                    "{}: the circular fill overlaps the prepared pipe",
                    end.part
                ));
            }
        }
        let world_bead = crate::transform_brep(&bead, world, false)?;
        let (low, high) = fit::bounds(&world_bead);
        let mut other: Vec<_> = ctx
            .scene
            .solids
            .iter()
            .filter(|(name, _)| {
                !ends.iter().any(|end| end.part == name.as_str()) && !fit::owned_by(name, &ctx.id)
            })
            .collect();
        other.sort_by_key(|(name, _)| *name);
        for (name, &handle) in other {
            let stock = crate::registered_solid_clone(handle)?;
            let (lo, hi) = fit::bounds(&stock);
            if lo.x > high.x + TOLERANCE
                || lo.y > high.y + TOLERANCE
                || lo.z > high.z + TOLERANCE
                || hi.x < low.x - TOLERANCE
                || hi.y < low.y - TOLERANCE
                || hi.z < low.z - TOLERANCE
            {
                continue;
            }
            let stock = crate::transform_brep(&stock, local, false)?;
            let overlap = fit::common_volume(&bead, &stock).map_err(|error| {
                format!("{name}: could not check circular fill clearance: {error}")
            })?;
            if overlap > 1e-9 {
                return Err(format!("the circular fill would overlap {name}"));
            }
        }
        Some(world_bead)
    } else {
        None
    };

    let prepared: Vec<_> = parts
        .into_iter()
        .map(|(end, body)| crate::transform_brep(&body, world, false).map(|body| (end, body)))
        .collect::<Result<_, _>>()?;
    let mut result = FeatureResult::empty(&ctx.id, &ctx.feature_type);
    result.weld_source_seam = Some(a.face.clone());
    result.paths.push((format!("{}:Seam", ctx.id), vec![seam]));
    result.points.push((
        format!("{}:Callout", ctx.id),
        ScenePoint::model(origin.add(x.scale(outer))),
    ));
    result.weld_joint_solids = ends.iter().map(|end| end.part.clone()).collect();
    for (end, body) in prepared {
        if let Some(prior) = &end.opposite_bevel {
            result.preserved_circumferential_supports.push((end.part.clone(), prior.clone()));
        }
        result
            .added
            .push(if ctx.scene.owning_component(&end.part).is_some() {
                crate::feature_pipeline::component::register_context_member(body, &end.part)
            } else {
                common::register_added(body, &end.part)
            });
        result.removed.push(end.part.clone());
    }
    if let Some(bead) = bead {
        result.deposited_length = Some(TAU * root);
        let outside = origin.add(x.scale(outer));
        result.circumferential_groove = Some(CircumferentialGroove {
            id: ctx.id.clone(),
            solids: [a.part.clone(), b.part.clone()],
            faces: [a.face.clone(), b.face.clone()],
            wall_thicknesses: [
                a.outer.radius - a.inner.radius,
                b.outer.radius - b.inner.radius,
            ],
            centre: origin,
            axis: z,
            root: origin.add(x.scale(root)),
            toes: [outside.sub(z.scale(width)), outside.add(z.scale(width))],
            normals: [x.scale(slope).add(z), x.scale(slope).sub(z)],
        });
        result.added.push(common::register_added(bead, &ctx.id));
        super::super::paint_bead(&ctx.id, colour);
    } else {
        result.weld_path_limit = Some(
            "A circumferential pass needs the generated bead and both prepared pipe supports"
                .into(),
        );
    }
    Ok(result)
}
