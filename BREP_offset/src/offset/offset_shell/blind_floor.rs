//! Positive parallel body when a circular, flat-bottomed blind bore still
//! has a floor. For a convex polyhedron with the bore filled, the only
//! points to remove are inside the cylinder over its mouth. In this column
//! the nearest material is on the floor, wall or rim. A meridian of the
//! new boundary therefore follows a radius-d arc about the rim until it
//! meets the translated floor or the inward-offset wall, whichever comes
//! first. Building those rings directly keeps even a short wall distinct
//! from the edge of the floor.
use super::debug_enabled;
use super::blind_dimple::{blind_wall, fill, volume_agrees};
use crate::analytic_surface::AnalyticSurface;
use crate::topology::{BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, LoopRecord, VertexRecord};
use crate::{make_arc, make_line, make_plane, make_revolution, NurbsCurve, NurbsSurface, Vec3};
use std::f64::consts::{FRAC_PI_2, TAU};

pub(crate) fn grow_to_floor(source: &BrepSolid, d: f64) -> Option<BrepSolid> {
    let wall = blind_wall(source)?;
    let AnalyticSurface::RuledRevolution { frame, rho0, height, .. } = wall.surface.analytic()? else {
        return None;
    };
    let r = *rho0;
    let eps = 1e-8 * crate::solid_scale(source);
    if wall.same_sense == (*height > 0.) || !(d > eps && r > eps) {
        return None;
    }
    let (filled, mouth, floor) = fill(source, wall, frame.axis)?;
    let (centre, out) = end_plane(source, mouth, frame.origin, frame.axis)?;
    let (base, normal) = end_plane(source, floor, frame.origin, frame.axis)?;
    let h = centre.sub(base).dot(out);
    if !(normal.dot(out) > 0. && h > eps) {
        return None;
    }
    // At height q above the mouth the rolled arc has advanced u inwards.
    // Compute it without subtracting two nearly equal squares.
    let q = (d - h).max(0.);
    let u = if h >= d { d } else { (h * (2. * d - h)).sqrt() };
    if !(r - u > eps) || (h > d && h - d <= eps) || !volume_agrees(source, &filled, r, h)? {
        return None;
    }
    let (body, images) = crate::blend::convex_parallel::convex_polyhedron_parallel(&filled, d).ok()??;
    let top = images.iter().position(|id| *id == Some(mouth))?;
    let bore = Profile { centre, out, r, h, d, q, u };
    let result = bore.build(body, top, None, false)?;
    result.validate().is_empty().then_some(result)
}

pub(super) fn end_plane(
    source: &BrepSolid, id: u64, axis_origin: Vec3, axis: Vec3,
) -> Option<(Vec3, Vec3)> {
    // Read both end planes incident to the wall. Sampling just beyond the
    // floor cannot distinguish the inside of a very shallow bore.
    let face = source.shells[0].faces.iter().find(|f| f.id == id)?;
    let AnalyticSurface::Plane { origin, u_dir, v_dir, .. } = face.surface.analytic()? else {
        return None;
    };
    let n = u_dir.cross(*v_dir).normalized().ok()?;
    let centre = axis_origin.add(axis.scale(origin.sub(axis_origin).dot(axis)));
    Some((centre, if face.same_sense { n } else { n.scale(-1.) }))
}

pub(super) struct Profile {
    pub(super) centre: Vec3,
    pub(super) out: Vec3,
    pub(super) r: f64,
    pub(super) h: f64,
    pub(super) d: f64,
    pub(super) q: f64,
    pub(super) u: f64,
}

fn planar(edge: &EdgeRecord, surface: &NurbsSurface, forward: bool) -> Option<NurbsCurve> {
    Some(
        brep_geometry::pcurve::affine_pcurve_on_range(surface, &edge.curve, edge.t0, edge.t1, forward, 1e-8)
            .ok()??
            .curve,
    )
}

impl Profile {
    // A through profile continues to the exit cap. Otherwise it ends
    // on the floor, or at a single pole when the ball covers the mouth.
    pub(super) fn build(
        self, mut body: BrepSolid, top: usize, through: Option<usize>, rolled: bool,
    ) -> Option<BrepSolid> {
        let Self { centre, out, r, h, d, q, u } = self;
        let x = out.perpendicular().ok()?;
        let y = out.cross(x);
        let radius = r - u;
        let phi = u.atan2(q);
        let middle = |z| centre.add(out.scale(z));
        let point = |rho, z| middle(z).add(x.scale(rho));
        let arc = make_arc(point(r, 0.), x, out, d, FRAC_PI_2, FRAC_PI_2 + phi).ok()?;
        let mut profile = vec![(arc, q, radius)];
        if through.is_some() {
            let wall = make_line(point(radius, 0.), point(radius, -h)).ok()?;
            let exit = make_arc(point(r, -h), x, out, d, 2. * FRAC_PI_2, 3. * FRAC_PI_2).ok()?;
            profile.extend([(wall, -h, radius), (exit, -h - d, r)]);
        } else if radius > 0. && h > d {
            profile.push((make_line(point(radius, 0.), point(radius, d - h)).ok()?, d - h, radius));
        }
        let faces = &body.shells[0].faces;
        let loops = || faces.iter().flat_map(|f| &f.loops);
        let mut id = body
            .edges
            .iter()
            .map(|e| e.id)
            .chain(body.vertices.iter().map(|v| v.id))
            .chain(faces.iter().map(|f| f.id))
            .chain(loops().map(|lp| lp.id))
            .chain(loops().flat_map(|lp| &lp.coedges).map(|c| c.id))
            .max()?;
        // Four ids at the mouth, nine per strip, three for the floor.
        id.checked_add(7 + 9 * profile.len() as u64)?;
        let mut take = || {
            id += 1;
            id
        };
        let edge = |id, curve: NurbsCurve, a, b| EdgeRecord {
            id,
            curve,
            t0: 0.,
            t1: 1.,
            start_vertex_id: a,
            end_vertex_id: b,
            degenerate: false,
            name: None,
        };
        let mut v = take();
        body.vertices.push(VertexRecord { id: v, point: point(r, d) });
        let mut ring = edge(take(), make_arc(middle(d), x, y, r, 0., TAU).ok()?, v, v);
        let cap = &mut body.shells[0].faces[top];
        cap.loops.push(LoopRecord {
            id: take(),
            coedges: vec![CoedgeRecord {
                id: take(),
                edge_id: ring.id,
                forward: false,
                pcurve: planar(&ring, &cap.surface, false)?,
            }],
        });
        // Each strip owns one seam used in both directions. Reuse the
        // lower circle as the next strip's upper circle, then as the floor
        // wire. Revolution u follows the ring, v follows the meridian.
        for (curve, z, end_radius) in profile {
            let next = take();
            body.vertices.push(VertexRecord { id: next, point: point(end_radius, z) });
            let bottom = if end_radius == 0. {
                let pole = make_line(middle(z), middle(z)).ok()?;
                EdgeRecord { degenerate: true, ..edge(take(), pole, next, next) }
            } else {
                edge(take(), make_arc(middle(z), x, y, end_radius, 0., TAU).ok()?, next, next)
            };
            let surface = if rolled {
                super::rolled_pocket::turn(centre, out, x, &curve, end_radius == 0.)?
            } else {
                make_revolution(centre, out, &curve, TAU).ok().or_else(|| {
                    // The residual cylinder and the rim share a *positive*
                    // radius by construction. Check the complete arc's control
                    // hull before accepting such a small ring.
                    if !crate::switch!("BREP_OFFSET_RESOLVED_RIM", true) {
                        return None;
                    }
                    let built = brep_geometry::surface::revolve_clear_of_axis(centre, out, &curve, 0.5 * radius)?;
                    os_debug!("blind floor: resolved small ring");
                    Some(built)
                })?
            };
            let seam = edge(take(), curve, v, next);
            let mut coedges = Vec::new();
            for (e, forward, a, b, c, d) in [
                (ring.id, true, 0., 0., 1., 0.),
                (seam.id, true, 1., 0., 1., 1.),
                (bottom.id, false, 1., 1., 0., 1.),
                (seam.id, false, 0., 1., 0., 0.),
            ] {
                coedges.push(CoedgeRecord {
                    id: take(),
                    edge_id: e,
                    forward,
                    pcurve: make_line(Vec3::new(a, b, 0.), Vec3::new(c, d, 0.)).ok()?,
                });
            }
            body.shells[0].faces.push(FaceRecord {
                id: take(),
                surface,
                same_sense: true,
                loops: vec![LoopRecord { id: take(), coedges }],
                name: None,
            });
            body.edges.extend([ring, seam]);
            ring = bottom;
            v = next;
        }
        if radius == 0. {
            body.edges.push(ring);
            return Some(body);
        }
        if let Some(bottom) = through {
            let cap = body.shells[0].faces.get_mut(bottom)?;
            cap.loops.push(LoopRecord {
                id: take(),
                coedges: vec![CoedgeRecord {
                    id: take(),
                    edge_id: ring.id,
                    forward: true,
                    pcurve: planar(&ring, &cap.surface, true)?,
                }],
            });
            body.edges.push(ring);
            body.genus += 1;
            return Some(body);
        }
        let floor = make_plane(middle(d - h).sub(x.add(y).scale(radius)), x, y, 2. * radius, 2. * radius).ok()?;
        let c = CoedgeRecord { id: take(), edge_id: ring.id, forward: true, pcurve: planar(&ring, &floor, true)? };
        body.shells[0].faces.push(FaceRecord {
            id: take(),
            surface: floor,
            same_sense: true,
            loops: vec![LoopRecord { id: take(), coedges: vec![c] }],
            name: None,
        });
        body.edges.push(ring);
        Some(body)
    }
}
