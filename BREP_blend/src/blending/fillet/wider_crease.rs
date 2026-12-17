//! A convex box upright meeting the crease of two earlier equal rounds.
//! Past their radius the ball cannot roll inside both earlier cylinders.
//! The upright instead ends in the last ball, tangent to both side planes
//! and the top plane. Only the material outside that sweep in the corner
//! column is removed.

use super::edges::{per_edge_name, resolve_edge_by_point};
use crate::blend::homothetic_crease::cylinder_of;
use crate::env_read::Mode;
use crate::topology::{EdgeRecord, FaceRecord};
use crate::{
    AffineTransform, AnalyticSurface, BooleanOperation, BooleanOptions, BrepSolid, Vec3,
    boolean_operation, make_box_brep, make_cylinder_brep, make_sphere_brep, solid_mass_properties,
    transform_brep,
};
use std::f64::consts::PI;

const ANGULAR_TOL: f64 = 1e-9;

pub(super) fn retry(
    solid: &BrepSolid,
    picks: [Vec3; 2],
    edge_names: Option<&[String]>,
    radius: f64,
    name: Option<&str>,
) -> Option<BrepSolid> {
    let mode = crate::mode_switch!("BREP_FILLET_WIDER_CONVEX_CREASE", true);
    if mode == Mode::Off {
        return None;
    }
    let corner = Corner::of(solid, picks, radius)?;
    let name_for = |index| per_edge_name(edge_names, name, index);
    let built = corner.cut(
        solid,
        radius,
        name_for(corner.upright),
        name_for(1 - corner.upright),
    );
    if mode == Mode::Check {
        match built {
            Some((_, volume)) => eprintln!(
                "wider convex crease: refusal -> build at radius {radius:.9}, volume {volume:.9}"
            ),
            None => eprintln!(
                "wider convex crease: certified corner at radius {radius:.9}, cut declined"
            ),
        }
        return None;
    }
    built.map(|(body, _)| body)
}

struct Corner {
    base: Vec3,
    axes: [Vec3; 3],
    lengths: [f64; 3],
    prior_radius: f64,
    upright: usize,
}

fn plane(face: &FaceRecord) -> Option<(Vec3, Vec3)> {
    let AnalyticSurface::Plane {
        origin,
        u_dir,
        v_dir,
        ..
    } = face.surface.analytic()?
    else {
        return None;
    };
    let outward = u_dir.cross(*v_dir).normalized().ok()?;
    Some((
        *origin,
        outward.scale(if face.same_sense { 1.0 } else { -1.0 }),
    ))
}

fn ends(edge: &EdgeRecord) -> [u64; 2] {
    [edge.start_vertex_id, edge.end_vertex_id]
}

impl Corner {
    fn of(solid: &BrepSolid, picks: [Vec3; 2], radius: f64) -> Option<Self> {
        let [shell] = solid.shells.as_slice() else {
            return None;
        };
        if !solid.kind.is_solid()
            || solid.genus != 0
            || shell.faces.len() != 8
            || shell.faces.iter().any(|face| face.loops.len() != 1)
        {
            return None;
        }
        let first = resolve_edge_by_point(solid, picks[0]).ok()?;
        let second = resolve_edge_by_point(solid, picks[1]).ok()?;
        let sites = [
            super::analyze::edge_and_faces(solid, first).ok()?,
            super::analyze::edge_and_faces(solid, second).ok()?,
        ];
        let upright = sites.iter().position(|(edge, faces)| {
            !edge.degenerate
                && edge.curve.degree == 1
                && faces.len() == 2
                && faces.iter().all(|face| plane(face).is_some())
        })?;
        let (line, walls) = &sites[upright];
        let (crease, rounds) = &sites[1 - upright];
        let [round1, round2] = rounds.as_slice() else {
            return None;
        };
        let (axis1_point, axis1, prior_radius) = cylinder_of(&round1.surface)?;
        let (axis2_point, axis2, other_radius) = cylinder_of(&round2.surface)?;
        let (chain, closed) = crate::blend::smooth_chain_members(solid, line.id).ok()?;
        if closed || chain.len() != 2 || !chain.contains(&crease.id) {
            return None;
        }

        let junction = ends(line)
            .into_iter()
            .find(|id| ends(crease).contains(id))?;
        let base_id = ends(line).into_iter().find(|id| *id != junction)?;
        let crown_id = ends(crease).into_iter().find(|id| *id != junction)?;
        let point = |id| solid.vertices.iter().find(|v| v.id == id).map(|v| v.point);
        let base = point(base_id)?;
        let join = point(junction)?;
        let rise = join.sub(base);
        let z = rise.normalized().ok()?;
        let (_, wall1) = plane(walls[0])?;
        let (_, wall2) = plane(walls[1])?;
        let (mut x, mut y) = (wall1.scale(-1.0), wall2.scale(-1.0));
        if x.cross(y).dot(z) < 0.0 {
            std::mem::swap(&mut x, &mut y);
        }
        if x.dot(y).abs().max(x.dot(z).abs()).max(y.dot(z).abs()) > ANGULAR_TOL {
            return None;
        }
        let axes = [x, y, z];
        let mut min = [0.0_f64; 3];
        let mut lengths = [0.0_f64; 3];
        for vertex in &solid.vertices {
            let local = vertex.point.sub(base);
            for (i, axis) in axes.iter().enumerate() {
                let distance = local.dot(*axis);
                min[i] = min[i].min(distance);
                lengths[i] = lengths[i].max(distance);
            }
        }
        let tol = 1e-9 * lengths.into_iter().fold(1.0_f64, f64::max);
        if min.iter().any(|&lo| lo < -tol)
            || !(prior_radius > tol && radius > prior_radius + tol)
            || lengths.iter().any(|&length| radius + tol >= length)
            || (other_radius - prior_radius).abs() > tol
        {
            return None;
        }
        let height = lengths[2];
        let pin = join.add(x.add(y).scale(prior_radius));
        if (height - rise.length() - prior_radius).abs() > tol
            || point(crown_id)?
                .sub(pin.add(z.scale(prior_radius)))
                .length()
                > tol
            || pin.sub(axis1_point).cross(axis1).length() > tol
            || pin.sub(axis2_point).cross(axis2).length() > tol
            || axis1.dot(axis2).abs() > ANGULAR_TOL
            || [axis1, axis2]
                .iter()
                .any(|a| a.cross(x).length().min(a.cross(y).length()) > ANGULAR_TOL)
        {
            return None;
        }

        // The six outward supports must bound a box with this upright at
        // its corner. This excludes the complementary room and inner walls.
        let mut supports = [false; 6];
        for face in &shell.faces {
            if face.id == round1.id || face.id == round2.id {
                continue;
            }
            let (origin, normal) = plane(face)?;
            let i = axes
                .iter()
                .position(|&axis| normal.cross(axis).length() <= ANGULAR_TOL)?;
            let upper = normal.dot(axes[i]) > 0.0;
            let slot = i * 2 + usize::from(upper);
            let bound = if upper { lengths[i] } else { 0.0 };
            if supports[slot] || (origin.sub(base).dot(axes[i]) - bound).abs() > tol {
                return None;
            }
            supports[slot] = true;
        }
        let corner = Self {
            base,
            axes,
            lengths,
            prior_radius,
            upright,
        };
        // The two earlier rounds run the length of their top walls. In
        // their overlap, integrating the squared quarter-circle inset adds
        // R³(5/3 − π/2) back to the volume with both strips subtracted.
        let [width, depth, height] = lengths;
        let r = prior_radius;
        let expected = width * depth * height - (width + depth) * r * r * (1.0 - PI / 4.0)
            + r.powi(3) * (5.0 / 3.0 - PI / 2.0);
        let volume = solid_mass_properties(solid).ok()?.volume;
        (supports.into_iter().all(|found| found) && volume_agrees(volume, expected))
            .then_some(corner)
    }

    fn cut(
        &self,
        solid: &BrepSolid,
        radius: f64,
        upright_name: Option<&str>,
        crease_name: Option<&str>,
    ) -> Option<(BrepSolid, f64)> {
        let [x, y, z] = self.axes;
        let [width, depth, height] = self.lengths;
        let base = self.base;
        let end = height - radius;
        let pad = self.prior_radius / 2.0;
        let offset = base.add(x.add(y).scale(radius));
        let mut upright =
            make_cylinder_brep(offset.sub(z.scale(pad)), z, radius, end + pad).ok()?;
        let mut ball = make_sphere_brep(offset.add(z.scale(end)), radius, z).ok()?;
        for face in &mut upright.shells[0].faces {
            if cylinder_of(&face.surface).is_some() {
                face.name = upright_name.map(str::to_owned);
            }
        }
        for face in &mut ball.shells[0].faces {
            face.name = crease_name.map(str::to_owned);
        }
        let corner = make_box_brep(
            Vec3::new(-pad, -pad, -pad),
            radius + pad,
            radius + pad,
            height + 2.0 * pad,
        )
        .ok()?;
        let placement = AffineTransform::new([
            x.x, y.x, z.x, base.x, x.y, y.y, z.y, base.y, x.z, y.z, z.z, base.z, 0.0, 0.0, 0.0, 1.0,
        ])
        .ok()?;
        let corner = transform_brep(&corner, placement, false).ok()?;
        let options = BooleanOptions::default();
        let sweep = boolean_operation(&upright, &ball, BooleanOperation::Union, &options).ok()?;
        let tool = boolean_operation(&corner, &sweep, BooleanOperation::Subtract, &options).ok()?;
        let built = boolean_operation(solid, &tool, BooleanOperation::Subtract, &options).ok()?;
        if built.shells.len() != 1 || !built.kind.is_solid() || !built.validate().is_empty() {
            return None;
        }
        // The new quarter-cylinder removes its corner strip. Its spherical
        // cap removes an additional πr³/12. The old strips survive outside
        // the column, with their lengths shortened by the new radius.
        let quarter_loss = 1.0 - PI / 4.0;
        let expected = width * depth * height
            - (width + depth - 2.0 * radius) * self.prior_radius.powi(2) * quarter_loss
            - height * radius.powi(2) * quarter_loss
            - PI * radius.powi(3) / 12.0;
        let volume = solid_mass_properties(&built).ok()?.volume;
        volume_agrees(volume, expected).then_some((built, volume))
    }
}

fn volume_agrees(volume: f64, expected: f64) -> bool {
    expected.is_finite() && expected > 0.0 && (volume - expected).abs() <= 1e-7 * expected
}

