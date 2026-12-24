use super::{Frame, Profile, WeldMachine};
use crate::geom::segment_triangle_distance;
use crate::model::{Bounds3, Link, LinkShape, LinkSolid, Point3, RigidTransform};
use crate::multiaxis::sim::machine::LinkShapeGeometry;
use crate::{MeshSnapshot, ProjectionMode, Runner, TreeIndex, TriangleIndex};

#[derive(Clone, Debug)]
pub(super) struct Contact {
    pub link: String,
    pub obstacle: String,
    pub point: Option<Point3>,
}

pub(super) struct Clearance<'a> {
    pub machine: &'a WeldMachine,
    pub solids: &'a [LinkSolid],
    pub obstacles: MeshClearance<'a>,
    pub part_in_base: RigidTransform,
}

pub(super) struct MeshClearance<'a> {
    pub mesh: &'a MeshSnapshot,
    pub index: TreeIndex,
    pub open: Vec<String>,
}

#[derive(Clone, Copy)]
struct Placed<'a> {
    solid: &'a LinkSolid,
    pose: RigidTransform,
    bounds: Bounds3,
    movement: f64,
}

impl Clearance<'_> {
    pub fn check(
        &self,
        frame: &Frame,
        from: &[f64],
        to: &[f64],
        runner: &mut Runner<'_>,
    ) -> Result<Option<Contact>, crate::cancel::Cancelled> {
        let placed: Vec<_> = self
            .solids
            .iter()
            .map(|solid| {
                let pose = match solid.link {
                    Link::Base => RigidTransform::identity(),
                    Link::Part => self.part_in_base,
                    Link::Joint { index } => frame.links[index],
                    Link::Tool => frame.tcp,
                };
                Placed {
                    solid,
                    pose,
                    bounds: pose.apply_bounds(&bounds(&solid.shape)),
                    movement: motion_bound(self.machine, solid.link, shape_radius(&solid.shape), from, to),
                }
            })
            .collect();

        let mut possible = None;
        for (i, body) in placed.iter().enumerate() {
            runner.token().check()?;
            if matches!(body.solid.link, Link::Joint { .. } | Link::Tool) {
                if let Some(contact) = self.obstacles.against_mesh(body, self.machine.clearance_mm, runner)? {
                    if contact.point.is_some() {
                        return Ok(Some(contact));
                    }
                    possible.get_or_insert(contact);
                }
            }
            for other in &placed[i + 1..] {
                if body.solid.link == other.solid.link
                    || matches!(body.solid.link, Link::Base | Link::Part)
                        && matches!(other.solid.link, Link::Base | Link::Part)
                {
                    continue;
                }
                if !body
                    .bounds
                    .expanded(body.movement + self.machine.clearance_mm)
                    .intersects(&other.bounds.expanded(other.movement))
                {
                    continue;
                }
                let witness = inclusion(body, other).or_else(|| inclusion(other, body));
                let contact = Contact {
                    link: body.solid.name.clone(),
                    obstacle: other.solid.name.clone(),
                    point: witness,
                };
                if contact.point.is_some() {
                    return Ok(Some(contact));
                }
                possible.get_or_insert(contact);
            }
        }
        Ok(possible)
    }
}

impl MeshClearance<'_> {
    /// Test the shape at one pose, with additional growth bounding its motion
    /// over the interval. Positive growth can mark a candidate, never a witness.
    pub(super) fn check_shape(
        &self,
        solid: &LinkSolid,
        pose: RigidTransform,
        movement: f64,
        clearance: f64,
        runner: &mut Runner<'_>,
    ) -> Result<Option<Contact>, crate::cancel::Cancelled> {
        self.against_mesh(&Placed {
            solid, pose, bounds: pose.apply_bounds(&bounds(&solid.shape)), movement,
        }, clearance, runner)
    }

    fn against_mesh(
        &self,
        body: &Placed<'_>,
        clearance: f64,
        runner: &mut Runner<'_>,
    ) -> Result<Option<Contact>, crate::cancel::Cancelled> {
        let growing = clearance + body.movement;
        let into_local = body.pose.inverse();
        let mut possible = None;
        for id in self
            .index
            .query(&body.bounds.expanded(growing), ProjectionMode::Xyz)
        {
            runner.work(1, "weld-machine-clearance", 0, 0)?;
            let triangle = self.mesh.triangle(id);
            let tri = triangle.vertices().map(|p| into_local.apply_point(p));
            let obstacle = &self.mesh.face_of(id).solid;
            if let Some(witness) = triangle_contact(&body.solid.shape, tri, 0.0) {
                return Ok(Some(Contact {
                    link: body.solid.name.clone(),
                    obstacle: obstacle.clone(),
                    point: Some(body.pose.apply_point(witness)),
                }));
            }
            if possible.is_none() && triangle_contact(&body.solid.shape, tri, growing).is_some() {
                possible = Some(Contact {
                    link: body.solid.name.clone(),
                    obstacle: obstacle.clone(),
                    point: None,
                });
            }
        }

        // A complete link can be inside a closed mesh without intersecting a
        // face. Check a point strictly inside the link against each solid.
        let center = body.pose.apply_point(center(&body.solid.shape));
        let ray = Bounds3::from_point(center);
        let mut crossings = std::collections::BTreeMap::<&str, Vec<f64>>::new();
        for id in self.index.query(&ray, ProjectionMode::Xy) {
            runner.work(1, "weld-machine-containment", 0, 0)?;
            let name = &self.mesh.face_of(id).solid;
            if self.open.binary_search(name).is_ok() {
                continue;
            }
            let tri = self.mesh.triangle(id).vertices();
            if let Some(z) =
                crate::stock_sim::vertical_ray_hit(tri[0], tri[1], tri[2], center.x, center.y)
            {
                crossings
                    .entry(name)
                    .or_default()
                    .push(z);
            }
        }
        for (obstacle, mut crossings) in crossings {
            crossings.sort_by(f64::total_cmp);
            crossings.dedup_by(|a, b| (*a - *b).abs() <= 1e-8);
            let below = crossings.partition_point(|&z| z < center.z - 1e-8);
            let above = crossings.len() - crossings.partition_point(|&z| z <= center.z + 1e-8);
            if below % 2 == 1 && above % 2 == 1 {
                return Ok(Some(Contact {
                    link: body.solid.name.clone(),
                    obstacle: obstacle.into(),
                    point: Some(center),
                }));
            }
        }
        Ok(possible)
    }
}

pub(super) fn shape_radius(shape: &LinkShape) -> f64 {
    let local = bounds(shape);
    Point3::from(std::array::from_fn(|i| {
        local.min.axis(i).abs().max(local.max.axis(i).abs())
    })).length()
}

pub(super) fn motion_bound(
    machine: &WeldMachine, link: Link, radius: f64, from: &[f64], to: &[f64],
) -> f64 {
    let end = match link {
        Link::Base | Link::Part => return 0.0,
        Link::Joint { index } => index + 1,
        Link::Tool => from.len(),
    };
    let mut lever = radius
        + if link == Link::Tool {
            machine.tool_in_flange.translation.length()
        } else {
            0.0
        };
    let mut bound = 0.0;
    for i in (0..end).rev() {
        let half = (to[i] - from[i]).abs() * 0.5;
        match &machine.profile {
            Profile::Articulated { joints } => {
                bound += lever * half.to_radians();
                lever += joints[i].joint_in_parent.translation.length();
            }
            Profile::Gantry { head, .. } if i >= 3 => {
                bound += lever * half.to_radians();
                let head = head.as_ref().expect("rotary gantry axes have a head");
                lever += if i == 4 {
                    head.tilt_origin.length()
                } else {
                    head.swivel_origin.length()
                };
            }
            Profile::Gantry { .. } => bound += half,
        }
    }
    bound
}

fn bounds(shape: &LinkShape) -> Bounds3 {
    match *shape {
        LinkShape::Box { min, max } => Bounds3::new(min, max),
        LinkShape::Cylinder {
            base,
            axis,
            radius,
            height,
        } => {
            let axis = axis.normalized().expect("validated cylinder");
            let extent = Point3::from(std::array::from_fn(|i| {
                radius * (1.0 - axis.axis(i).powi(2)).max(0.0).sqrt()
            }));
            let tip = base.add(axis.scale(height));
            Bounds3::new(base.min(tip).sub(extent), base.max(tip).add(extent))
        }
    }
}

fn center(shape: &LinkShape) -> Point3 {
    match *shape {
        LinkShape::Box { min, max } => min.lerp(max, 0.5),
        LinkShape::Cylinder {
            base, axis, height, ..
        } => base.add(
            axis.normalized()
                .expect("validated cylinder")
                .scale(height * 0.5),
        ),
    }
}

fn inclusion(body: &Placed<'_>, container: &Placed<'_>) -> Option<Point3> {
    let inverse = container.pose.inverse();
    let mut points = vec![center(&body.solid.shape)];
    match body.solid.shape {
        LinkShape::Box { min, max } => {
            points.extend((0..8).map(|mask| {
                Point3::from(std::array::from_fn(|i| {
                    if mask & (1 << i) == 0 {
                        min.axis(i)
                    } else {
                        max.axis(i)
                    }
                }))
            }));
        }
        LinkShape::Cylinder {
            base,
            axis,
            radius,
            height,
        } => {
            let axis = axis.normalized().expect("validated cylinder");
            let x = crate::geom::perpendicular(axis).scale(radius);
            let y = axis.cross(x);
            for cap in [base, base.add(axis.scale(height))] {
                points.extend([cap, cap.add(x), cap.sub(x), cap.add(y), cap.sub(y)]);
            }
        }
    }
    points
        .into_iter()
        .map(|local| body.pose.apply_point(local))
        .find(|&world| {
            container
                .solid
                .shape
                .contains_local(inverse.apply_point(world))
        })
}

fn clip(polygon: &[Point3], axis: Point3, threshold: f64) -> Vec<Point3> {
    let Some(&last) = polygon.last() else {
        return Vec::new();
    };
    let mut a = last;
    let mut da = a.dot(axis) - threshold;
    let mut result = Vec::with_capacity(polygon.len() + 1);
    for &b in polygon {
        let db = b.dot(axis) - threshold;
        if (da < 0.0) != (db < 0.0) {
            result.push(a.lerp(b, da / (da - db)));
        }
        if db >= 0.0 {
            result.push(b);
        }
        a = b;
        da = db;
    }
    result
}

/// A witness at expansion 0 lies on the original triangle inside the solid.
/// Positive expansion uses a conservative superset of the clearance region.
fn triangle_contact(shape: &LinkShape, tri: [Point3; 3], grow: f64) -> Option<Point3> {
    match *shape {
        LinkShape::Box { min, max } => {
            let mut polygon = tri.to_vec();
            for (i, axis) in [Point3::X, Point3::Y, Point3::Z].into_iter().enumerate() {
                polygon = clip(&polygon, axis, min.axis(i) - grow);
                polygon = clip(&polygon, axis.scale(-1.0), -max.axis(i) - grow);
            }
            polygon.first().copied()
        }
        LinkShape::Cylinder {
            base,
            axis,
            radius,
            height,
        } => {
            let axis = axis.normalized().expect("validated cylinder");
            let tip = base.add(axis.scale(height));
            if segment_triangle_distance(base, tip, tri) > radius + grow {
                return None;
            }
            let polygon = clip(&tri, axis, base.dot(axis) - grow);
            let polygon = clip(&polygon, axis.scale(-1.0), -tip.dot(axis) - grow);
            if polygon.is_empty() {
                return None;
            }
            let normal = tri[1].sub(tri[0]).cross(tri[2].sub(tri[0]));
            let denominator = normal.dot(axis);
            if denominator != 0.0 {
                let along = normal.dot(tri[0].sub(base)) / denominator;
                let p = base.add(axis.scale(along));
                if (-grow..=height + grow).contains(&along)
                    && (0..3).all(|i| {
                        tri[(i + 1) % 3]
                            .sub(tri[i])
                            .cross(p.sub(tri[i]))
                            .dot(normal)
                            >= 0.0
                    })
                {
                    return Some(p);
                }
            }
            let project = |p: Point3| {
                let d = p.sub(base);
                d.sub(axis.scale(d.dot(axis)))
            };
            for (i, &a) in polygon.iter().enumerate() {
                let b = polygon[(i + 1) % polygon.len()];
                let pa = project(a);
                let d = project(b).sub(pa);
                let t = if d.length_squared() > 0.0 {
                    (-pa.dot(d) / d.length_squared()).clamp(0.0, 1.0)
                } else {
                    0.0
                };
                if pa.add(d.scale(t)).length() <= radius + grow {
                    return Some(a.lerp(b, t));
                }
            }
            None
        }
    }
}
