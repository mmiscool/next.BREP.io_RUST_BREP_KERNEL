use crate::{KernelRefusal, KernelStage, OrRefuse};
use super::*;

/// Extend a hole-wall offset carrier's trim past the opening planes it
/// pierces, so the arrangement — not a rim weld — closes the opening.
///
/// `offset_face_carrier` trims the offset carrier with the parametric IMAGE
/// of the source trim: every source rim point moves `distance` along the
/// local surface normal. When the hole wall meets the pierced face
/// perpendicularly, that image stays in the opening plane and the coplanar
/// rim welds close the shell. When the wall is OBLIQUE (tilted drill axis)
/// or CONICAL, the normal has a component along the opening normal and the
/// image rim leaves the plane — for a tilted cylinder it oscillates
/// sinusoidally about it (z = z₀ + d·n_z(θ)), for a cone it is a coaxial
/// circle shifted along the axis by d·sin(half-angle). The pair imprint
/// against the opening plane then only exists where the image OVERSHOOTS
/// the plane; on the fall-short side the offset skin ends mid-air inside
/// the material, the source rim and the image rim both stay one-use, and
/// the honesty gate refuses the shell.
///
/// The correct opening wall is the piece of the ORIGINAL pierced face's
/// plane between the source rim and the offset carrier's exact plane
/// section (Parasolid hollow semantics: the cavity is trimmed by the
/// opening surface). That is precisely what the arrangement already builds
/// on its own whenever the offset carrier REACHES through the plane — the
/// carrier × opening-plane imprint is the exact conic (analytic plane ×
/// quadric SSI), the carrier keeps its main fragment, and the wall
/// fragment on the opening plane is the flat annulus between the drilled
/// rim and that conic. So instead of welding the gap after assembly,
/// rebuild the qualifying carrier's trim as the full-period band of its
/// surface extended to the surface's own v-domain ends, which lie beyond
/// the opening planes (drill tools always overshoot the stock). Exactness
/// is free: the new rims are surface isolines and the conic trims come
/// from the analytic intersection.
///
/// Qualification is deliberately narrow so every landed lane keeps its
/// existing path (straight holes: coplanar rim-pair welds; a frustum's outer
/// wall: the carrier is grown to its opening plane and the imprint cuts it,
/// `fallshort_opening_reach`):
/// - the carrier face is a closed band: nothing but closed full-period
///   rims (exactly two), face-local seams, and degenerate placeholders;
/// - each rim edge is shared with a PLANAR opening face as an INNER
///   (hole) loop of that face — an outer-loop rim is the frustum lane,
///   where the opening face ends at the wall and the closure is the annulus
///   the opening plane cuts;
/// - the rim's offset image genuinely leaves the opening plane (beyond
///   the weld tolerance band) — an in-plane image is the straight-hole
///   lane;
/// - both surface v-domain ends clear their opening planes on the far
///   side, so the extended band genuinely reaches through both openings
///   (when the surface itself stops short, nothing can close the shell
///   and the honest refusal stands).
pub(super) fn extend_offset_carriers_past_open_hole_rims(
    carriers: &mut [Carrier],
    source: &BrepSolid,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    smooth_pairs: &HashSet<(usize, usize)>,
    scale: f64,
) -> Result<HashSet<usize>, KernelRefusal> {
    let weld_band = 2e-3f64.max(scale * 5e-5);
    let source_edge_by_id = source
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let mut extended = HashSet::default();
    'carrier: for index in 0..carriers.len() {
        if !matches!(carriers[index].kind, OffsetFaceRole::Offset) {
            continue;
        }
        // Smooth-synchronized carriers had boundary curves rewritten against
        // their tangent neighbours; leave them to that machinery.
        if smooth_pairs
            .iter()
            .any(|(first, second)| *first == index || *second == index)
        {
            continue;
        }
        let Some(source_face) = source_faces
            .iter()
            .find(|face| face.id == carriers[index].source_face_id)
        else {
            continue;
        };
        let mut local_uses = HashMap::<u64, usize>::default();
        for coedge in source_face
            .loops
            .iter()
            .flat_map(|loop_record| &loop_record.coedges)
        {
            *local_uses.entry(coedge.edge_id).or_default() += 1;
        }
        // A closed band trims to nothing but rims + face-local seams.
        let mut rims = Vec::new();
        for (loop_index, loop_record) in source_face.loops.iter().enumerate() {
            for (coedge_index, coedge) in loop_record.coedges.iter().enumerate() {
                let Some(edge) = source_edge_by_id.get(&coedge.edge_id) else {
                    continue 'carrier;
                };
                if edge.degenerate {
                    continue;
                }
                match local_uses[&coedge.edge_id] {
                    2 => {}
                    1 if edge.start_vertex_id == edge.end_vertex_id => {
                        rims.push((loop_index, coedge_index, (*edge).clone()));
                    }
                    _ => continue 'carrier,
                }
            }
        }
        if rims.len() != 2 {
            continue;
        }
        let carrier_face = carriers[index].solid.shells[0].faces[0].clone();
        let surface = carrier_face.surface.clone();
        let [su0, su1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
        let [sv0, sv1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
        let v_mid = (sv0 + sv1) * 0.5;
        // The band must close in u (a periodic wall around the hole bore).
        if surface
            .evaluate(su0, v_mid).or_refuse(KernelStage::Refine, "evaluate")?
            .sub(surface.evaluate(su1, v_mid).or_refuse(KernelStage::Refine, "evaluate")?)
            .length()
            > weld_band
        {
            continue;
        }
        let mut rim_planes = Vec::new();
        for (loop_index, coedge_index, rim_edge) in &rims {
            let source_coedge = &source_face.loops[*loop_index].coedges[*coedge_index];
            // Full-period rim: its pcurve sweeps the whole u domain.
            let [p0, p1] = source_coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
            let mut u_low = f64::MAX;
            let mut u_high = f64::MIN;
            let mut v_mean = 0.0f64;
            for sample in 0..=32 {
                let uv = source_coedge
                    .pcurve
                    .evaluate(p0 + (p1 - p0) * sample as f64 / 32.0).or_refuse(KernelStage::Refine, "evaluate")?;
                u_low = u_low.min(uv.x);
                u_high = u_high.max(uv.x);
                v_mean += uv.y / 33.0;
            }
            let u_span = su1 - su0;
            if (u_low - su0).abs() > u_span * 1e-3 || (u_high - su1).abs() > u_span * 1e-3 {
                continue 'carrier;
            }
            // The rim must bound a PLANAR opening face as an INNER loop.
            let Some(opening) = source_faces.iter().find(|face| {
                opening_set.contains(&face.id)
                    && face
                        .loops
                        .iter()
                        .flat_map(|loop_record| &loop_record.coedges)
                        .any(|coedge| coedge.edge_id == rim_edge.id)
            }) else {
                continue 'carrier;
            };
            let Some((plane_point, plane_normal)) =
                planar_surface_frame(&opening.surface, weld_band)?
            else {
                continue 'carrier;
            };
            let mut rim_loop_area = None;
            let mut largest_other = 0.0f64;
            for loop_record in &opening.loops {
                let area = parameter_space_area(&FaceRecord {
                    id: 0,
                    surface: opening.surface.clone(),
                    same_sense: true,
                    loops: vec![loop_record.clone()],
                    name: None,
                }).or_refuse(KernelStage::Refine, "parameter_space_area")?
                .abs();
                if loop_record
                    .coedges
                    .iter()
                    .any(|coedge| coedge.edge_id == rim_edge.id)
                {
                    rim_loop_area = Some(area);
                } else {
                    largest_other = largest_other.max(area);
                }
            }
            let Some(rim_loop_area) = rim_loop_area else {
                continue 'carrier;
            };
            if rim_loop_area >= largest_other {
                continue 'carrier;
            }
            // The offset image of the rim must genuinely leave the plane
            // (the carrier mirrors the source loop/coedge structure 1:1).
            let image_coedge = &carrier_face.loops[*loop_index].coedges[*coedge_index];
            let Some(image_edge) = carriers[index]
                .solid
                .edges
                .iter()
                .find(|edge| edge.id == image_coedge.edge_id)
            else {
                continue 'carrier;
            };
            let mut off_plane = 0.0f64;
            for sample in 0..=32 {
                let point = image_edge.curve.evaluate(
                    image_edge.t0 + (image_edge.t1 - image_edge.t0) * sample as f64 / 32.0,
                ).or_refuse(KernelStage::Refine, "evaluate")?;
                off_plane = off_plane.max(point.sub(plane_point).dot(plane_normal).abs());
            }
            if off_plane <= weld_band {
                continue 'carrier;
            }
            rim_planes.push((v_mean, plane_point, plane_normal));
        }
        // Pair each surface v-domain end with the opening plane of the rim
        // nearer to it, and require the extended isoline to clear that plane
        // on the far side (opposite the band interior).
        rim_planes.sort_by(|first, second| first.0.total_cmp(&second.0));
        let interior = surface.evaluate((su0 + su1) * 0.5, v_mid).or_refuse(KernelStage::Refine, "evaluate")?;
        for (v_end, (_, plane_point, plane_normal)) in [(sv0, rim_planes[0]), (sv1, rim_planes[1])]
        {
            let interior_sign = interior.sub(plane_point).dot(plane_normal).signum();
            let iso = surface.iso_curve_v(v_end).or_refuse(KernelStage::Refine, "iso_curve_v")?;
            let [t0, t1] = iso.domain().or_refuse(KernelStage::Refine, "domain")?;
            for sample in 0..=32 {
                let point = iso.evaluate(t0 + (t1 - t0) * sample as f64 / 32.0).or_refuse(KernelStage::Refine, "evaluate")?;
                if point.sub(plane_point).dot(plane_normal) * interior_sign > -weld_band {
                    continue 'carrier;
                }
            }
        }
        // Rebuild the carrier as the full-domain band with exact isoline
        // rims — structurally the same face a freshly made cylinder/cone
        // side carries, which is the arrangement's best-tested input.
        let winding = parameter_space_area(&carrier_face).or_refuse(KernelStage::Refine, "parameter_space_area")?;
        let bottom_rim = surface.iso_curve_v(sv0).or_refuse(KernelStage::Refine, "iso_curve_v")?;
        let top_rim = surface.iso_curve_v(sv1).or_refuse(KernelStage::Refine, "iso_curve_v")?;
        let seam = surface.iso_curve_u(su0).or_refuse(KernelStage::Refine, "iso_curve_u")?;
        let [bottom_t0, bottom_t1] = bottom_rim.domain().or_refuse(KernelStage::Refine, "domain")?;
        let [top_t0, top_t1] = top_rim.domain().or_refuse(KernelStage::Refine, "domain")?;
        let corner_bottom = surface.evaluate(su0, sv0).or_refuse(KernelStage::Refine, "evaluate")?;
        let corner_top = surface.evaluate(su0, sv1).or_refuse(KernelStage::Refine, "evaluate")?;
        let flat = |u: f64, v: f64| Vec3::new(u, v, 0.0);
        let mut coedges = vec![
            CoedgeRecord {
                id: 1,
                edge_id: 1,
                forward: true,
                pcurve: crate::make_line(flat(su0, sv0), flat(su1, sv0)).or_refuse(KernelStage::Refine, "make_line")?,
            },
            CoedgeRecord {
                id: 2,
                edge_id: 3,
                forward: true,
                pcurve: crate::make_line(flat(su1, sv0), flat(su1, sv1)).or_refuse(KernelStage::Refine, "make_line")?,
            },
            CoedgeRecord {
                id: 3,
                edge_id: 2,
                forward: false,
                pcurve: crate::make_line(flat(su1, sv1), flat(su0, sv1)).or_refuse(KernelStage::Refine, "make_line")?,
            },
            CoedgeRecord {
                id: 4,
                edge_id: 3,
                forward: false,
                pcurve: crate::make_line(flat(su0, sv1), flat(su0, sv0)).or_refuse(KernelStage::Refine, "make_line")?,
            },
        ];
        if winding < 0.0 {
            coedges.reverse();
            for coedge in &mut coedges {
                coedge.forward = !coedge.forward;
                coedge.pcurve = coedge.pcurve.reversed().or_refuse(KernelStage::Refine, "reversed")?;
            }
        }
        os_debug!(
            "carrier[{index}] src={} extended past opening planes: band v=({sv0:.4},{sv1:.4})",
            carriers[index].source_face_id,
        );
        carriers[index].solid = BrepSolid {
            mass_properties_cache: Default::default(),
            cells: Default::default(),
            id: carriers[index].solid.id,
            vertices: vec![
                VertexRecord {
                    id: 1,
                    point: corner_bottom,
                },
                VertexRecord {
                    id: 2,
                    point: corner_top,
                },
            ],
            edges: vec![
                EdgeRecord {
                    id: 1,
                    curve: bottom_rim,
                    t0: bottom_t0,
                    t1: bottom_t1,
                    start_vertex_id: 1,
                    end_vertex_id: 1,
                    degenerate: false,
                    name: None,
                },
                EdgeRecord {
                    id: 2,
                    curve: top_rim,
                    t0: top_t0,
                    t1: top_t1,
                    start_vertex_id: 2,
                    end_vertex_id: 2,
                    degenerate: false,
                    name: None,
                },
                EdgeRecord {
                    id: 3,
                    curve: seam,
                    t0: sv0,
                    t1: sv1,
                    start_vertex_id: 1,
                    end_vertex_id: 2,
                    degenerate: false,
                    name: None,
                },
            ],
            shells: vec![ShellRecord {
                id: 1,
                faces: vec![FaceRecord {
                    id: carrier_face.id,
                    surface,
                    same_sense: carrier_face.same_sense,
                    loops: vec![LoopRecord { id: 1, coedges }],
                    name: carrier_face.name.clone(),
                }],
            }],
            genus: 0,
            kind: crate::BodyKind::Solid,
        };
        extended.insert(index);
    }
    Ok(extended)
}

/// Fall-short curved carriers: the sibling disease to the oblique-bore lane
/// above, on the OTHER side of the opening. When a retained CURVED face meets
/// an opening face and its centre of curvature lies BEYOND the opening
/// surface, the offset image of the shared rim moves INTO the material —
/// radial offsetting scales the trim away from the plane. E.g. a sphere gouge
/// whose centre sits outside the box: cavity radius r offsets to r+d, and a
/// rim point p on the opening plane maps to c + (r+d)/r·(p−c), strictly on
/// the material side whenever c is beyond the plane. The trimmed carrier then
/// NEVER reaches the opening surface, the carrier × opening-wall SSI finds
/// nothing (correctly — the trimmed patches are disjoint), the offset skin
/// ends mid-air, and the honesty gate refuses the shell.
///
/// The cure is the oblique lane's cure: rebuild the qualifying carrier's trim
/// so the surface reaches THROUGH the opening plane and let the arrangement
/// cut it back with the exact plane × quadric section. Here the trim becomes
/// the surface's FULL domain (a gouge rim is a partial arc chain against the
/// opening's outer loop — there is no band structure to preserve); a pole at
/// a v-domain end collapses to a degenerate edge exactly like a freshly made
/// sphere face, the arrangement's best-tested input.
///
/// Qualification (narrow, so every landed lane keeps its path):
/// - Offset carrier, curved, not smooth-paired, not rebuilt by the oblique
///   lane above;
/// - the source face shares a non-degenerate edge with a PLANAR opening face;
/// - that rim's offset image falls ENTIRELY on the material side of the
///   opening plane (beyond the weld band) — an image that reaches or crosses
///   the plane is the arrangement's ordinary imprint case (it needs no help);
/// - the surface's full domain genuinely crosses the opening plane on the
///   outside — a surface that stops at the opening (cone base, frustum caps)
///   keeps its ruled-weld lane;
/// - the surface closes in u, so the full-domain face is seam-gluable.
pub(super) fn extend_fallshort_curved_carriers(
    carriers: &mut [Carrier],
    source: &BrepSolid,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    smooth_pairs: &HashSet<(usize, usize)>,
    already_extended: &HashSet<usize>,
    scale: f64,
    distance: f64,
) -> Result<usize, KernelRefusal> {
    let weld_band = 2e-3f64.max(scale * 5e-5);
    let source_edge_by_id = source
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let mut extended = 0usize;
    'carrier: for index in 0..carriers.len() {
        if !matches!(carriers[index].kind, OffsetFaceRole::Offset)
            || already_extended.contains(&index)
        {
            continue;
        }
        if smooth_pairs
            .iter()
            .any(|(first, second)| *first == index || *second == index)
        {
            continue;
        }
        let Some(source_face) = source_faces
            .iter()
            .find(|face| face.id == carriers[index].source_face_id)
        else {
            continue;
        };
        // Affine carriers translate along their normal: the shared rim's
        // image stays on the opening surface by construction.
        if source_face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
            continue;
        }
        let carrier_face = carriers[index].solid.shells[0].faces[0].clone();
        let surface = carrier_face.surface.clone();
        let [su0, su1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
        let [sv0, sv1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
        let v_mid = (sv0 + sv1) * 0.5;
        // The full-domain rebuild needs a seam-gluable (u-closed) surface.
        if surface
            .evaluate(su0, v_mid).or_refuse(KernelStage::Refine, "evaluate")?
            .sub(surface.evaluate(su1, v_mid).or_refuse(KernelStage::Refine, "evaluate")?)
            .length()
            > weld_band
        {
            continue;
        }
        let mut qualifies = false;
        'rims: for (loop_index, loop_record) in source_face.loops.iter().enumerate() {
            for (coedge_index, coedge) in loop_record.coedges.iter().enumerate() {
                let Some(edge) = source_edge_by_id.get(&coedge.edge_id) else {
                    continue;
                };
                if edge.degenerate {
                    continue;
                }
                let Some(opening) = source_faces.iter().find(|face| {
                    opening_set.contains(&face.id)
                        && face
                            .loops
                            .iter()
                            .flat_map(|loop_record| &loop_record.coedges)
                            .any(|other| other.edge_id == coedge.edge_id)
                }) else {
                    continue;
                };
                let Some((plane_point, mut plane_normal)) =
                    planar_surface_frame(&opening.surface, weld_band)?
                else {
                    continue;
                };
                // Orient the plane normal OUTWARD (off the material) via the
                // opening face's own oriented normal. A revolved cap's
                // parameterization can be degenerate at some boundary uv
                // (partials vanish on the axis) — probe coedge midpoints
                // until one yields a normal; none at all disqualifies the rim
                // rather than failing the whole shell.
                let Some(outward) = opening
                    .loops
                    .iter()
                    .flat_map(|loop_record| &loop_record.coedges)
                    .find_map(|opening_coedge| {
                        let [p0, p1] = opening_coedge.pcurve.domain().ok()?;
                        let opening_uv =
                            opening_coedge.pcurve.evaluate((p0 + p1) * 0.5).ok()?;
                        face_normal(opening, opening_uv.x, opening_uv.y).ok()
                    })
                else {
                    continue;
                };
                if plane_normal.dot(outward) < 0.0 {
                    plane_normal = plane_normal.scale(-1.0);
                }
                // A CLOSED full rim on the opening's OUTER loop is the ruled
                // weld's territory (a dome/frustum lateral ending at its cap:
                // the exact band between the coaxial rims is the landed
                // closure). A closed rim qualifies here only as an INNER
                // (hole) loop — a pocket carved interior to the opening face.
                // Open arc chains (a gouge across the face's outer boundary)
                // always qualify: no band structure exists for them.
                if edge.start_vertex_id == edge.end_vertex_id {
                    let mut rim_loop_area = None;
                    let mut largest_other = 0.0f64;
                    for loop_record in &opening.loops {
                        let area = parameter_space_area(&FaceRecord {
                            id: 0,
                            surface: opening.surface.clone(),
                            same_sense: true,
                            loops: vec![loop_record.clone()],
                            name: None,
                        }).or_refuse(KernelStage::Refine, "parameter_space_area")?
                        .abs();
                        if loop_record
                            .coedges
                            .iter()
                            .any(|other| other.edge_id == coedge.edge_id)
                        {
                            rim_loop_area = Some(area);
                        } else {
                            largest_other = largest_other.max(area);
                        }
                    }
                    let Some(rim_loop_area) = rim_loop_area else {
                        continue;
                    };
                    if rim_loop_area >= largest_other {
                        continue;
                    }
                }
                // Fall-short: the rim's offset image sits strictly on the
                // material side (the carrier mirrors the source loop/coedge
                // structure 1:1 — a missing mirror means another lane already
                // reshaped this carrier).
                let Some(image_coedge) = carrier_face
                    .loops
                    .get(loop_index)
                    .and_then(|loop_record| loop_record.coedges.get(coedge_index))
                else {
                    continue 'carrier;
                };
                let Some(image_edge) = carriers[index]
                    .solid
                    .edges
                    .iter()
                    .find(|edge| edge.id == image_coedge.edge_id)
                else {
                    continue 'carrier;
                };
                let mut falls_short = true;
                for sample in 0..=16 {
                    let point = image_edge.curve.evaluate(
                        image_edge.t0 + (image_edge.t1 - image_edge.t0) * sample as f64 / 16.0,
                    ).or_refuse(KernelStage::Refine, "evaluate")?;
                    if point.sub(plane_point).dot(plane_normal) > -weld_band {
                        falls_short = false;
                        break;
                    }
                }
                if !falls_short {
                    continue;
                }
                // The full domain must genuinely cross the opening plane —
                // otherwise extension cannot reach it either and the honest
                // refusal stands.
                let mut crosses = false;
                'grid: for iu in 0..=16 {
                    for iv in 0..=16 {
                        let point = surface.evaluate(
                            su0 + (su1 - su0) * iu as f64 / 16.0,
                            sv0 + (sv1 - sv0) * iv as f64 / 16.0,
                        ).or_refuse(KernelStage::Refine, "evaluate")?;
                        if point.sub(plane_point).dot(plane_normal) > weld_band {
                            crosses = true;
                            break 'grid;
                        }
                    }
                }
                if crosses {
                    qualifies = true;
                    break 'rims;
                }
            }
        }
        if !qualifies {
            continue;
        }
        if rebuild_carrier_full_domain(
            &mut carriers[index],
            source_face,
            weld_band,
            distance,
            index,
            "a fall-short opening rim",
        )? {
            extended += 1;
        }
    }
    Ok(extended)
}

/// CUT-RIM lane: a retained face whose rim with a PLANAR opening runs ACROSS
/// its surface — a boolean cut of a loft wall or of an extruded free-form
/// wall, rather than an opening at the surface's own v end — has its offset
/// carrier built over the FULL RECTANGLE of its surface's domain, so that the
/// opening plane truncates the offset skin the way it does on every other
/// road. Returns the source solid with that face's trim so rebuilt, for the
/// carrier to be built over (the carve's own substitution), or `None`.
///
/// `offset_face_carrier` trims the carrier with the parametric image of the
/// source trim, so a carrier built over the cut face ends at the cut rim's
/// image. For an inward shell that image lies INSIDE the material wherever
/// the plane rises away from the wall (the free-form prism cut at 0.08, over
/// part of its rim) and outside wherever the plane dips (the rest of it) —
/// the MIXED rim — or inside all round (the twisted loft's oblique cut).
/// Where it is inside the carrier never reaches the opening, the pair imprint
/// finds nothing, the rim dangles and the rim band lane corked it BELOW the
/// plane: the twisted loft's oblique cut validated 14.172505 against the plane
/// bracket 14.242887, 0.49 % short, and the void under its band was material
/// (the cork witness 0.149 from retained material at d = 0.3, 2026-09-18). The
/// mixed rim refused by name.
///
/// Neither `fallshort_opening_reach` (it grows the DOMAIN along the rulings
/// from the surface's own v end, which a cut rim does not sit at) nor
/// `extend_fallshort_curved_carriers` (u-closed surfaces whose image falls
/// short ENTIRELY, rebuilt with a seam after the fact) reaches such a rim.
/// This lane rebuilds the SOURCE trim before the carrier is fitted, so the
/// carrier is the full-domain offset with a four-sided trim — the isolines at
/// u₀, u₁, v₀ and v₁ — which the smooth-junction sync then rewrites against
/// its tangent neighbours exactly as it does any other carrier (the walls of
/// a C1 free-form prism are all smooth-paired, and a carrier reshaped AFTER
/// that sync would lose it). The skin runs through the plane on the inside
/// stretches and past it on the outside ones; the carrier × opening-plane
/// imprint cuts the exact trace, the arrangement keeps the fragments on the
/// material side, and the wall on the plane is the region between the source
/// rim and that trace.
///
/// Qualification, narrow so every landed lane keeps its path: an inward
/// shell; a face that is not u-closed (a tilted drill's wall is the seam
/// lanes' — its full domain is a band with a seam, not a rectangle, and
/// `oblique_through_hole_rim_pair_still_refuses` pins that road); an AFFINE
/// face only where its rim image falls short of the plane by more than the
/// weld band (a drafted wall; a perpendicular wall's image lies in the
/// plane and keeps the ordinary road);
/// a non-degenerate rim shared with a PLANAR opening whose uv trace is NOT a
/// v-isoline at either domain end (an end rim is the reach lane's); and the
/// surface's full domain crossing the plane on the outside, so the rebuilt
/// trim genuinely reaches through it. It is NOT gated on the rim image
/// falling short: the mixed prism's inside stretch sits under the weld band
/// (1e-3 at d = 0.3) and read as "reaches everywhere", and a cut rim whose
/// image lies wholly past the plane is truncated by the same imprint either
/// way (the widening loft cut at 0.08 reads its plane bracket on both roads).
/// A face with more than one loop keeps its own trim: the rectangle would
/// drop the holes.
pub(super) fn cut_rim_full_rectangle_source(
    source: &BrepSolid,
    face: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    distance: f64,
) -> Result<Option<BrepSolid>, KernelRefusal> {
    if distance <= 0.0 || face.loops.len() != 1 {
        return Ok(None);
    }
    let affine = face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")?;
    let scale = crate::solid_scale(source);
    let weld_band = 2e-3f64.max(scale * 5e-5);
    let surface = &face.surface;
    let [su0, su1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [sv0, sv1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let v_span = (sv1 - sv0).abs().max(1.0);
    // A u-closed surface (a tilted drill through a box) is the seam lanes'
    // territory: its full domain is a band with a seam, not a rectangle.
    if surface
        .evaluate(su0, (sv0 + sv1) * 0.5).or_refuse(KernelStage::Refine, "evaluate")?
        .sub(surface.evaluate(su1, (sv0 + sv1) * 0.5).or_refuse(KernelStage::Refine, "evaluate")?)
        .length()
        <= weld_band
    {
        return Ok(None);
    }
    let edge_by_id = source
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let offsets = face_offsets(face);
    // Every TANGENT junction with a retained neighbour must run along a
    // domain isoline, so the rectangle keeps it as one of its four sides and
    // the smooth-junction sync still finds its image (`carrier_use_imaging`).
    // A sharp junction needs no image — the pair imprint cuts it — and a
    // drafted extrude's trapezoid sides run diagonally across their affine
    // patch. A face whose tangent junction is a curved trim boundary keeps
    // its own trim: the 2026-09-06 fillet-rail document's rebuilt fillet
    // face had six uses in its source loop and four in its carrier's, and
    // the sync indexed the sixth — a panic on master until this decline.
    let v_band = 1e-9 * v_span;
    let u_band = 1e-9 * (su1 - su0).abs().max(1.0);
    for coedge in face.loops.iter().flat_map(|record| &record.coedges) {
        let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        let Some((mate, mate_use)) = junction_mate(source_faces, face, coedge.edge_id) else {
            continue;
        };
        if opening_set.contains(&mate.id) || !uses_are_tangent(face, coedge, mate, mate_use)? {
            continue;
        }
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let mut on = [true; 4];
        for sample in 0..=8 {
            let uv = coedge.pcurve.evaluate(q0 + (q1 - q0) * sample as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
            on[0] &= (uv.x - su0).abs() <= u_band;
            on[1] &= (uv.x - su1).abs() <= u_band;
            on[2] &= (uv.y - sv0).abs() <= v_band;
            on[3] &= (uv.y - sv1).abs() <= v_band;
        }
        if !on.iter().any(|hit| *hit) {
            os_debug!(
                "cut-rim lane: source face {} keeps its trim — its TANGENT junction with retained \
                 face {} (edge {}) runs along no domain isoline, so a rectangle would lose it",
                face.id,
                mate.id,
                coedge.edge_id
            );
            return Ok(None);
        }
    }
    let mut qualifies = false;
    for coedge in face.loops.iter().flat_map(|record| &record.coedges) {
        let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        let Some((opening, _)) = junction_mate(source_faces, face, coedge.edge_id)
            .filter(|(mate, _)| opening_set.contains(&mate.id))
        else {
            continue;
        };
        let Some((plane_point, mut plane_normal)) = planar_surface_frame(&opening.surface, weld_band)? else {
            continue;
        };
        let Some(outward) = opening
            .loops
            .iter()
            .flat_map(|loop_record| &loop_record.coedges)
            .find_map(|opening_coedge| {
                let [p0, p1] = opening_coedge.pcurve.domain().ok()?;
                let opening_uv = opening_coedge.pcurve.evaluate((p0 + p1) * 0.5).ok()?;
                face_normal(opening, opening_uv.x, opening_uv.y).ok()
            })
        else {
            continue;
        };
        if plane_normal.dot(outward) < 0.0 {
            plane_normal = plane_normal.scale(-1.0);
        }
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let mut at_v_end = true;
        let mut deepest = f64::NEG_INFINITY;
        for sample in 0..=16 {
            let uv = coedge.pcurve.evaluate(q0 + (q1 - q0) * sample as f64 / 16.0).or_refuse(KernelStage::Refine, "evaluate")?;
            if (uv.y - sv0).abs() > 1e-9 * v_span && (uv.y - sv1).abs() > 1e-9 * v_span {
                at_v_end = false;
            }
            // How far the rim station's pointwise inward offset image sits on
            // the material side of the plane — a report quantity: the mixed
            // prism's inside stretch is under the weld band (1e-3 at d = 0.3),
            // so the rebuild is not gated on it. Every cut rim on a planar
            // opening takes this road, and the plane truncates the skin
            // whether the image was short of it or past it.
            if let Ok(image) = offsets.at(uv.x, uv.y, -distance) {
                deepest = deepest.max(-image.point.sub(plane_point).dot(plane_normal));
            }
        }
        if at_v_end {
            os_debug!("cut-rim lane: source face {} rim edge {} sits at a v end", face.id, coedge.edge_id);
            continue;
        }
        os_debug!(
            "cut-rim lane: source face {} rim edge {} image at most {deepest:.3e} inside the opening plane",
            face.id,
            coedge.edge_id
        );
        // An affine wall's rim image is a straight line a constant distance
        // from the plane: exactly in it for a wall perpendicular to the
        // opening (the ordinary planar case, left alone), d·sin(draft) short
        // for a DRAFTED wall — the drafted extrude's walls are affine
        // patches trimmed to trapezoids, whose carriers stopped 0.150 short
        // of the far cap at d = 0.5 on 17.5° walls. The band gate is safe
        // here because the shortfall does not vary along the rim.
        if affine && deepest <= weld_band {
            continue;
        }
        let mut crosses = false;
        'grid: for iu in 0..=16 {
            for iv in 0..=16 {
                let point = surface.evaluate(
                    su0 + (su1 - su0) * iu as f64 / 16.0,
                    sv0 + (sv1 - sv0) * iv as f64 / 16.0,
                ).or_refuse(KernelStage::Refine, "evaluate")?;
                if point.sub(plane_point).dot(plane_normal) > weld_band {
                    crosses = true;
                    break 'grid;
                }
            }
        }
        if !crosses {
            os_debug!(
                "cut-rim lane: source face {} never crosses opening {} over its full domain",
                face.id,
                opening.id
            );
            continue;
        }
        qualifies = true;
        break;
    }
    if !qualifies {
        return Ok(None);
    }
    os_debug!(
        "cut-rim lane: source face {} rebuilt over its full rectangle for the opening plane to truncate",
        face.id
    );
    Ok(Some(full_rectangle_face(source, face)?))
}

/// Replace one face's trim with its surface's parameter rectangle. Neighbour
/// carriers must subsequently cut this construction surface back to the skin.
pub(super) fn full_rectangle_face(source: &BrepSolid, face: &FaceRecord) -> Result<BrepSolid, KernelRefusal> {
    let surface = &face.surface;
    let [su0, su1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [sv0, sv1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    // The face's trim becomes the full rectangle: four isoline edges on four
    // new vertices appended to a copy of the source, the loop wound the way
    // the face's own trim was.
    let mut solid = source.clone();
    let mut next_id = solid
        .vertices
        .iter()
        .map(|vertex| vertex.id)
        .chain(solid.edges.iter().map(|edge| edge.id))
        .chain(solid.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| {
            face.loops
                .iter()
                .flat_map(|loop_record| loop_record.coedges.iter().map(|coedge| coedge.id).chain([loop_record.id]))
        }))
        .max()
        .unwrap_or(0)
        + 1;
    let mut vertex_ids = [0u64; 4];
    for (slot, (u, v)) in [(su0, sv0), (su1, sv0), (su1, sv1), (su0, sv1)].into_iter().enumerate() {
        solid.vertices.push(VertexRecord {
            id: next_id,
            point: surface.evaluate(u, v).or_refuse(KernelStage::Refine, "evaluate")?,
        });
        vertex_ids[slot] = next_id;
        next_id += 1;
    }
    let flat = |u: f64, v: f64| Vec3::new(u, v, 0.0);
    // Edges 0..4: v0 (0→1), u1 (1→2), v1 (3→2), u0 (0→3).
    let isolines = [
        (surface.iso_curve_v(sv0).or_refuse(KernelStage::Refine, "iso_curve_v")?, vertex_ids[0], vertex_ids[1], flat(su0, sv0), flat(su1, sv0), true),
        (surface.iso_curve_u(su1).or_refuse(KernelStage::Refine, "iso_curve_u")?, vertex_ids[1], vertex_ids[2], flat(su1, sv0), flat(su1, sv1), true),
        (surface.iso_curve_v(sv1).or_refuse(KernelStage::Refine, "iso_curve_v")?, vertex_ids[3], vertex_ids[2], flat(su1, sv1), flat(su0, sv1), false),
        (surface.iso_curve_u(su0).or_refuse(KernelStage::Refine, "iso_curve_u")?, vertex_ids[0], vertex_ids[3], flat(su0, sv1), flat(su0, sv0), false),
    ];
    let mut coedges = Vec::with_capacity(4);
    for (curve, start, end, from, to, forward) in isolines {
        let [t0, t1] = curve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let edge_id = next_id;
        next_id += 1;
        solid.edges.push(EdgeRecord {
            id: edge_id,
            curve,
            t0,
            t1,
            start_vertex_id: start,
            end_vertex_id: end,
            degenerate: false,
            name: None,
        });
        coedges.push(CoedgeRecord {
            id: next_id,
            edge_id,
            forward,
            pcurve: crate::make_line(from, to).or_refuse(KernelStage::Refine, "make_line")?,
        });
        next_id += 1;
    }
    if parameter_space_area(face).or_refuse(KernelStage::Refine, "parameter_space_area")? < 0.0 {
        coedges.reverse();
        for coedge in &mut coedges {
            coedge.forward = !coedge.forward;
            coedge.pcurve = coedge.pcurve.reversed().or_refuse(KernelStage::Refine, "reversed")?;
        }
    }
    let mut rebuilt = face.clone();
    rebuilt.loops = vec![LoopRecord { id: next_id, coedges }];
    for shell in &mut solid.shells {
        for existing in &mut shell.faces {
            if existing.id == face.id {
                *existing = rebuilt.clone();
            }
        }
    }
    Ok(solid)
}

/// An open fitted profile whose U trim stops strictly inside the natural
/// domain. Its V ends already span the profile, so only the two U ends need
/// construction reach. Closed directions and nonrectangular trims decline.
pub(super) fn open_profile_has_construction_headroom(face: &FaceRecord) -> Result<bool, KernelRefusal> {
    let surface = &face.surface;
    if surface.degree_u <= 1 || surface.degree_v <= 1 || surface.analytic().is_some()
        || face.loops.len() != 1 || face.loops[0].coedges.len() != 4
        || surface.control_points.iter().flatten().any(|point| point.w <= 0.0)
    {
        return Ok(false);
    }
    let (closed_u, closed_v) = surface.closed_directions().or_refuse(KernelStage::Refine, "closed_directions")?;
    if closed_u || closed_v { return Ok(false); }
    let [u0,u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0,v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let [a,b,c,d] = crate::offset_regularity::TrimRegion::from_face(face)?.bounds();
    let eu = (u1-u0)*1e-9;
    let ev = (v1-v0)*1e-9;
    if a <= u0+eu || b >= u1-eu || (c-v0).abs() > ev || (d-v1).abs() > ev {
        return Ok(false);
    }
    let mut sides = 0u8;
    for coedge in &face.loops[0].coedges {
        let controls = &coedge.pcurve.control_points;
        if controls.iter().any(|p| p.w <= 0.0) { return Ok(false); }
        let side = if controls.iter().all(|p| (p.x/p.w-a).abs() <= eu) { 1 }
            else if controls.iter().all(|p| (p.x/p.w-b).abs() <= eu) { 2 }
            else if controls.iter().all(|p| (p.y/p.w-c).abs() <= ev) { 4 }
            else if controls.iter().all(|p| (p.y/p.w-d).abs() <= ev) { 8 }
            else { return Ok(false); };
        if sides & side != 0 { return Ok(false); }
        sides |= side;
    }
    Ok(sides == 15)
}

/// Supply the reach that a non-ruled profile's requested U extension cannot
/// consume. The fitted surface already covers this natural domain; only its
/// copied source trim clips the sections. Planar neighbours likewise use
/// their construction rectangles instead of a scaled partial outline.
pub(super) fn open_section_construction(
    source: &BrepSolid,
    face: &FaceRecord,
    carrier: &BrepSolid,
    extension: &crate::CarrierExtension,
    distance: f64,
) -> Result<Option<BrepSolid>, KernelRefusal> {
    if !extension.is_active() { return Ok(None); }
    if face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        if face.loops.len() == 1
            && (face.loops[0].coedges.len() > 4 || outline_has_free_element(source, face)?)
        {
            return Ok(Some(full_rectangle_face(carrier, &carrier.shells[0].faces[0])?));
        }
        return Ok(None);
    }
    if (extension.u_min == 0.0 && extension.u_max == 0.0)
        || !open_profile_has_construction_headroom(face)?
    {
        return Ok(None);
    }
    let rectangle = full_rectangle_face(source, face)?;
    let full_face = rectangle.shells.iter().flat_map(|shell| &shell.faces).find(|other| other.id == face.id).unwrap();
    // Reusing a larger natural domain must pass the ordinary fold/carve gate
    // there too. A partial carve needs its own reach construction and declines.
    if carve_folded_support(&rectangle, full_face, distance)?.is_some() {
        return Ok(None);
    }
    Ok(Some(full_rectangle_face(carrier, &carrier.shells[0].faces[0])?))
}

/// End planes bound the central region of an open profile. At its two V
/// ends require the original tangent planar joins, so the only new trimming
/// decisions are the exact sections with the two offset U-end planes.
pub(super) fn open_profile_end_neighbours(
    index: usize,
    carriers: &[Carrier],
    source_faces: &[&FaceRecord],
) -> Result<Option<Vec<usize>>, KernelRefusal> {
    let Some(face) = source_faces.iter().find(|face| face.id == carriers[index].source_face_id) else { return Ok(None); };
    if !open_profile_has_construction_headroom(face)? { return Ok(None); }
    let [a,b,_,_] = crate::offset_regularity::TrimRegion::from_face(face)?.bounds();
    let eu = (b-a)*1e-9;
    let mut ends = Vec::new();
    for coedge in &face.loops[0].coedges {
        let Some((mate, mate_use)) = junction_mate(source_faces, face, coedge.edge_id) else { return Ok(None); };
        if !mate.surface.is_affine().or_refuse(KernelStage::Select, "is_affine")? { return Ok(None); }
        let Some((other, _)) = carriers.iter().enumerate().find(|(_, carrier)|
            carrier.source_face_id == mate.id && matches!(carrier.kind, OffsetFaceRole::Offset))
        else { return Ok(None); };
        let at_end = [a,b].iter().any(|u| coedge.pcurve.control_points.iter().all(|p| (p.x/p.w-u).abs() <= eu));
        if at_end {
            ends.push(other);
        } else if !uses_are_tangent(face, coedge, mate, mate_use)? {
            return Ok(None);
        }
    }
    Ok((ends.len() == 2).then_some(ends))
}

/// The outside-neighbour rule describes a convex spherical union component.
/// A spherical void has the opposite physical normal and must retain its
/// existing construction. Analytic recognition alone does not encode that
/// orientation; read the original face at a regular station too.
fn convex_sphere_source(face: &FaceRecord) -> Result<Option<crate::NurbsSurface>, KernelRefusal> {
    // Imported and canonical charts describe the same physical component.
    // Canonical and transposed sphere charts share the physical continuation rules.
    let canonical = brep_geometry::env_read::var("BREP_OFFSET_SPHERE_CHART_PARITY").as_deref() != Ok("0")
        && face.surface.analytic().and_then(|shape| shape.sphere_geometry()).is_some();
    let turned = if canonical { face.surface.clone() }
        else { crate::offset::transpose_offset_surface(&face.surface)? };
    let Some((center, _)) = turned.analytic().and_then(|shape| shape.sphere_geometry()) else { return Ok(None); };
    let [u0,u1] = face.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0,v1] = face.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let (u,v) = ((u0+u1)*0.5, (v0+v1)*0.5);
    let (Ok(point), Ok(normal)) = (face.surface.evaluate(u,v), face.surface.normal(u,v)) else { return Ok(None); };
    let outward = normal.scale(if face.same_sense { 1.0 } else { -1.0 });
    Ok((outward.dot(point.sub(center)) > 0.0).then_some(turned))
}

/// Rebuild an offset carrier as its surface's FULL-DOMAIN face: seam edge
/// used twice, v-domain ends as closed rims — or degenerate point edges when
/// the iso curve collapses (poles), matching a freshly made sphere face. Any
/// interior loops (holes) in the source trim disappear with the rebuild — the
/// surplus sheet is cut back by the imprint pairs + fragment classification.
/// Returns false (carrier untouched) when the surface is not u-closed.
fn rebuild_carrier_full_domain(
    carrier: &mut Carrier,
    source_face: &FaceRecord,
    weld_band: f64,
    distance: f64,
    index: usize,
    reason: &str,
) -> Result<bool, KernelRefusal> {
    let carrier_face = carrier.solid.shells[0].faces[0].clone();
    let mut surface = carrier_face.surface.clone();
    let [mut su0, mut su1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [mut sv0, mut sv1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let v_mid = (sv0 + sv1) * 0.5;
    // The full-domain rebuild needs a seam-gluable (u-closed) surface.
    if surface
        .evaluate(su0, v_mid).or_refuse(KernelStage::Refine, "evaluate")?
        .sub(surface.evaluate(su1, v_mid).or_refuse(KernelStage::Refine, "evaluate")?)
        .length()
        > weld_band
    {
        // A sphere's periodic direction can be V. Its cloned source trim
        // stops before the new offset neighbours; the same full-domain
        // construction must work in either chart. Normalize only a
        // proved sphere, preserving the physical face normal and
        // transforming every pcurve with its surface.
        if distance > 0.0 && brep_geometry::env_read::var("BREP_OFFSET_SPHERE_SECTION_REACH").as_deref() != Ok("0") {
            // This branch changes a V-periodic imported chart into a
            // U-periodic one. An already analytic source is not a chart
            // transposition candidate, even when neighbour parity is on.
            if let Some(transposed_source) = convex_sphere_source(source_face)?
                .filter(|_| source_face.surface.analytic().is_none())
            {
                let mut normalized = carrier.clone();
                let face = &mut normalized.solid.shells[0].faces[0];
                face.surface = crate::offset::transpose_offset_surface(&face.surface)?;
                face.same_sense = !face.same_sense;
                for coedge in face.loops.iter_mut().flat_map(|lp| &mut lp.coedges) {
                    for control in &mut coedge.pcurve.control_points {
                        std::mem::swap(&mut control.x, &mut control.y);
                    }
                }
                let mut source = source_face.clone();
                source.surface = transposed_source;
                source.same_sense = !source.same_sense;
                if rebuild_carrier_full_domain(&mut normalized, &source, weld_band, distance, index, reason)? {
                    os_debug!("carrier[{index}] sphere section reach: normalized periodic V chart");
                    *carrier = normalized;
                    return Ok(true);
                }
            }
        }
        return Ok(false);
    }
    // A SPHERE source gets its carrier rebuilt on the EXACT full offset
    // sphere. App-built sphere nets are v-clipped short of a pole, so
    // "full domain" of the fitted offset surface still misses a polar
    // cap; when the offset sphere pokes through the opening plane near
    // that pole (the missing-cap band is only a few degrees wide), the
    // rim arcs the shell needs run through the missing cap, the imprint
    // clips them away, and the loop on this carrier can never close.
    // The analytic rebuild also replaces the Greville fit's pole rows
    // (fit error grows unbounded at a degenerate row) with exact ones.
    if let Some(crate::AnalyticSurface::Sphere { frame, radius }) =
        crate::analytic_surface::recognize(&source_face.surface)
    {
        let mid = surface.evaluate((su0 + su1) * 0.5, (sv0 + sv1) * 0.5).or_refuse(KernelStage::Refine, "evaluate")?;
        let measured = mid.sub(frame.origin).length();
        let grown = radius + distance.abs();
        let shrunk = (radius - distance.abs()).abs();
        // The fitted carrier disambiguates cavity (grown) vs boss
        // (shrunk); the analytic radius itself stays exact.
        let target = if (measured - grown).abs() <= (measured - shrunk).abs() {
            grown
        } else {
            shrunk
        };
        if (measured - target).abs() <= weld_band.max(distance.abs() * 0.5) && target > weld_band {
            let full = crate::make_sphere_surface(frame.origin, target, frame.axis).or_refuse(KernelStage::Refine, "make_sphere_surface")?;
            let [fu0, fu1] = full.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
            let [fv0, fv1] = full.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
            let old_normal = surface.normal((su0 + su1) * 0.5, (sv0 + sv1) * 0.5).or_refuse(KernelStage::Refine, "normal")?;
            let radial = mid.sub(frame.origin).normalized().or_refuse(KernelStage::Refine, "normalized")?;
            let sample = full.evaluate((fu0 + fu1) * 0.5, (fv0 + fv1) * 0.5).or_refuse(KernelStage::Refine, "evaluate")?;
            let new_normal = full.normal((fu0 + fu1) * 0.5, (fv0 + fv1) * 0.5).or_refuse(KernelStage::Refine, "normal")?;
            let new_radial = sample.sub(frame.origin).normalized().or_refuse(KernelStage::Refine, "normalized")?;
            // The rebuilt net must agree with the fitted carrier on which
            // side the surface normal faces; a mismatch would silently
            // invert the face, so refuse the rebuild instead (the honest
            // refusal downstream is strictly better than a wrong solid).
            if (old_normal.dot(radial) > 0.0) == (new_normal.dot(new_radial) > 0.0) {
                os_debug!("carrier[{index}] rebuilt on the exact full offset sphere r={target:.6}");
                surface = full;
                (su0, su1, sv0, sv1) = (fu0, fu1, fv0, fv1);
            } else {
                os_debug!("carrier[{index}] sphere rebuild skipped: orientation mismatch");
            }
        } else {
            os_debug!(
                "carrier[{index}] sphere rebuild skipped: measured radius {measured:.6} \
                 matches neither grown nor shrunk offset of {radius:.6}"
            );
        }
    }
    let winding = parameter_space_area(&carrier_face).or_refuse(KernelStage::Refine, "parameter_space_area")?;
    let pole_point = |iso: &crate::NurbsCurve| -> Result<Option<Vec3>, KernelRefusal> {
        let [t0, t1] = iso.domain().or_refuse(KernelStage::Refine, "domain")?;
        let anchor = iso.evaluate(t0).or_refuse(KernelStage::Refine, "evaluate")?;
        let mut deviation = 0.0f64;
        for sample in 1..=8 {
            let point = iso.evaluate(t0 + (t1 - t0) * sample as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
            deviation = deviation.max(point.sub(anchor).length());
        }
        os_debug!("  pole probe: max deviation {deviation:.6}");
        Ok((deviation <= weld_band).then_some(anchor))
    };
    let bottom_iso = surface.iso_curve_v(sv0).or_refuse(KernelStage::Refine, "iso_curve_v")?;
    let top_iso = surface.iso_curve_v(sv1).or_refuse(KernelStage::Refine, "iso_curve_v")?;
    let bottom_pole = pole_point(&bottom_iso)?;
    let top_pole = pole_point(&top_iso)?;
    let corner_bottom = surface.evaluate(su0, sv0).or_refuse(KernelStage::Refine, "evaluate")?;
    let corner_top = surface.evaluate(su0, sv1).or_refuse(KernelStage::Refine, "evaluate")?;
    let seam = surface.iso_curve_u(su0).or_refuse(KernelStage::Refine, "iso_curve_u")?;
    let v_end_edge = |id: u64,
                      iso: crate::NurbsCurve,
                      pole: Option<Vec3>,
                      vertex: u64|
     -> Result<EdgeRecord, KernelRefusal> {
        Ok(match pole {
            Some(point) => EdgeRecord {
                id,
                curve: crate::make_line(point, point).or_refuse(KernelStage::Refine, "make_line")?,
                t0: 0.0,
                t1: 1.0,
                start_vertex_id: vertex,
                end_vertex_id: vertex,
                degenerate: true,
                name: None,
            },
            None => {
                let [t0, t1] = iso.domain().or_refuse(KernelStage::Refine, "domain")?;
                EdgeRecord {
                    id,
                    curve: iso,
                    t0,
                    t1,
                    start_vertex_id: vertex,
                    end_vertex_id: vertex,
                    degenerate: false,
                    name: None,
                }
            }
        })
    };
    let flat = |u: f64, v: f64| Vec3::new(u, v, 0.0);
    let mut coedges = vec![
        CoedgeRecord {
            id: 1,
            edge_id: 1,
            forward: true,
            pcurve: crate::make_line(flat(su0, sv0), flat(su1, sv0)).or_refuse(KernelStage::Refine, "make_line")?,
        },
        CoedgeRecord {
            id: 2,
            edge_id: 3,
            forward: true,
            pcurve: crate::make_line(flat(su1, sv0), flat(su1, sv1)).or_refuse(KernelStage::Refine, "make_line")?,
        },
        CoedgeRecord {
            id: 3,
            edge_id: 2,
            forward: false,
            pcurve: crate::make_line(flat(su1, sv1), flat(su0, sv1)).or_refuse(KernelStage::Refine, "make_line")?,
        },
        CoedgeRecord {
            id: 4,
            edge_id: 3,
            forward: false,
            pcurve: crate::make_line(flat(su0, sv1), flat(su0, sv0)).or_refuse(KernelStage::Refine, "make_line")?,
        },
    ];
    if winding < 0.0 {
        coedges.reverse();
        for coedge in &mut coedges {
            coedge.forward = !coedge.forward;
            coedge.pcurve = coedge.pcurve.reversed().or_refuse(KernelStage::Refine, "reversed")?;
        }
    }
    os_debug!(
        "carrier[{index}] src={} extended to full domain past {reason} \
         (poles: bottom={} top={})",
        carrier.source_face_id,
        bottom_pole.is_some(),
        top_pole.is_some(),
    );
    carrier.solid = BrepSolid {
        mass_properties_cache: Default::default(),
        cells: Default::default(),
        id: carrier.solid.id,
        vertices: vec![
            VertexRecord {
                id: 1,
                point: corner_bottom,
            },
            VertexRecord {
                id: 2,
                point: corner_top,
            },
        ],
        edges: vec![
            v_end_edge(1, bottom_iso, bottom_pole, 1)?,
            v_end_edge(2, top_iso, top_pole, 2)?,
            EdgeRecord {
                id: 3,
                curve: seam,
                t0: sv0,
                t1: sv1,
                start_vertex_id: 1,
                end_vertex_id: 2,
                degenerate: false,
                name: None,
            },
        ],
        shells: vec![ShellRecord {
            id: 1,
            faces: vec![FaceRecord {
                id: carrier_face.id,
                surface,
                same_sense: carrier_face.same_sense,
                loops: vec![LoopRecord { id: 1, coedges }],
                name: carrier_face.name.clone(),
            }],
        }],
        genus: 0,
        kind: crate::BodyKind::Solid,
    };
    Ok(true)
}

/// REFLEX-RIM lane: an offset carrier whose (curved, u-closed) source face
/// joins a RETAINED neighbour at a reflex edge cannot keep its source-sized
/// trim — the true offset∩offset junction lies PAST the cloned rim (miter
/// overshoot), and when the rim is an interior loop (a boss piercing the
/// face: cylinder through a cone) or a mid-surface arc, no amount of trim
/// stretching re-covers it (a hole excludes the junction band in uv
/// outright). Rebuild such carriers as full-domain faces: the imprint pairs
/// then carve the true junction into BOTH sheets as one shared cut and the
/// surplus is dropped by fragment classification. Runs on BOTH attempts (not
/// gated behind the extension retry): without it these shells close WRONGLY
/// (membrane caps over each rim copy), which is worse than any refusal.
pub(super) fn rebuild_reflex_rim_carriers(
    carriers: &mut [Carrier],
    source: &BrepSolid,
    source_faces: &[&FaceRecord],
    smooth_pairs: &HashSet<(usize, usize)>,
    scale: f64,
    distance: f64,
) -> Result<HashSet<usize>, KernelRefusal> {
    let weld_band = 2e-3f64.max(scale * 5e-5);
    let mut rebuilt = HashSet::default();
    for index in 0..carriers.len() {
        if !matches!(carriers[index].kind, OffsetFaceRole::Offset) {
            continue;
        }
        let Some(source_face) = source_faces
            .iter()
            .find(|face| face.id == carriers[index].source_face_id)
        else {
            continue;
        };
        // At a cropped sphere junction all participating supports need
        // construction reach: continuing only the sphere leaves the planar
        // or extruded neighbour clipped at the old sphere's section.
        if distance > 0.0 && brep_geometry::env_read::var("BREP_OFFSET_SPHERE_SECTION_REACH").as_deref() != Ok("0")
            && face_reflex_miter_tan(source, source_face)?.is_some()
            && (source_face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")?
                || (source_face.surface.degree_u == 1 && source_face.surface.control_points.len() == 2))
        {
            let mut spherical_neighbour = false;
            for neighbour in source_faces {
                if !source_faces_adjacent(source_face, neighbour) {
                    continue;
                }
                if convex_sphere_source(neighbour)?.is_some() {
                    spherical_neighbour = true;
                    break;
                }
            }
            if spherical_neighbour && rectangle_preserves_smooth_sides(
                index, source_face, carriers, source_faces, smooth_pairs)?
            {
                // Use the plane's natural domain, without sliding its net:
                // a uniform reflex pad also moves its tangent ends away
                // from the neighbouring extrusion's exact end isolines.
                let construction = if source_face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
                    carrier_solid(source, source_face.id, distance, 0.0)?
                } else {
                    carriers[index].solid.clone()
                };
                carriers[index].solid = full_rectangle_face(
                    &construction, &construction.shells[0].faces[0])?;
                os_debug!("carrier[{index}] src={} continued across cropped sphere junction", source_face.id);
                rebuilt.insert(index);
                continue;
            }
        }
        if smooth_pairs
            .iter()
            .any(|(first, second)| *first == index || *second == index)
        {
            continue;
        }
        if source_face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
            continue;
        }
        if face_reflex_miter_tan(source, source_face)?.is_none() {
            continue;
        }
        if rebuild_carrier_full_domain(
            &mut carriers[index],
            source_face,
            weld_band,
            distance,
            index,
            "a reflex junction rim",
        )? {
            rebuilt.insert(index);
        }
    }
    Ok(rebuilt)
}

/// A full rectangle may replace a cropped trim only when every synchronized
/// tangent join remains the same complete domain side. Positive pcurve weights
/// and their control hull prove the isoline; its ends prove full-side reach.
fn rectangle_preserves_smooth_sides(
    index: usize,
    face: &FaceRecord,
    carriers: &[Carrier],
    source_faces: &[&FaceRecord],
    smooth_pairs: &HashSet<(usize, usize)>,
) -> Result<bool, KernelRefusal> {
    let [u0,u1] = face.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0,v1] = face.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    for &(first, second) in smooth_pairs {
        let mate = if first == index { second } else if second == index { first } else { continue; };
        let Some(other) = source_faces.iter().find(|other| other.id == carriers[mate].source_face_id) else { return Ok(false); };
        for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
            if !other.loops.iter().flat_map(|lp| &lp.coedges).any(|other| other.edge_id == coedge.edge_id) {
                continue;
            }
            let controls = &coedge.pcurve.control_points;
            if controls.iter().any(|point| point.w <= 0.0) { return Ok(false); }
            let [t0,t1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
            let a = coedge.pcurve.evaluate(t0).or_refuse(KernelStage::Refine, "evaluate")?;
            let b = coedge.pcurve.evaluate(t1).or_refuse(KernelStage::Refine, "evaluate")?;
            let eu = (u1-u0).abs()*1e-9;
            let ev = (v1-v0).abs()*1e-9;
            let u_side = [u0,u1].iter().any(|u| controls.iter().all(|p| (p.x/p.w-u).abs() <= eu))
                && (a.y.min(b.y)-v0).abs() <= ev && (a.y.max(b.y)-v1).abs() <= ev;
            let v_side = [v0,v1].iter().any(|v| controls.iter().all(|p| (p.y/p.w-v).abs() <= ev))
                && (a.x.min(b.x)-u0).abs() <= eu && (a.x.max(b.x)-u1).abs() <= eu;
            if !u_side && !v_side { return Ok(false); }
        }
    }
    Ok(true)
}

/// The reflex neighbours of a continued sphere bound the other, convex
/// component of its cavity. Its full-domain sections partition the sphere
/// into several faces; every portion outside that component is real skin.
/// A single source seed cannot stand for all of those portions.
pub(super) fn continued_sphere_neighbours(
    index: usize,
    carriers: &[Carrier],
    source_faces: &[&FaceRecord],
    scale: f64,
) -> Result<Option<Vec<usize>>, KernelRefusal> {
    if brep_geometry::env_read::var("BREP_OFFSET_SPHERE_SECTION_REACH").as_deref() == Ok("0") {
        return Ok(None);
    }
    let own = &carriers[index];
    let Some(source) = source_faces.iter().find(|face| face.id == own.source_face_id) else { return Ok(None); };
    if (source.surface.analytic().is_some()
            && brep_geometry::env_read::var("BREP_OFFSET_SPHERE_CHART_PARITY").as_deref() == Ok("0"))
        || own.solid.shells[0].faces[0].surface.analytic().and_then(|shape| shape.sphere_geometry()).is_none()
    {
        return Ok(None);
    }
    if convex_sphere_source(source)?.is_none() { return Ok(None); }
    let mut neighbours = Vec::new();
    for face in source_faces.iter().filter(|face| face.id != source.id && source_faces_adjacent(source, face)) {
        let Some((other, _)) = carriers.iter().enumerate().find(|(_, carrier)|
            carrier.source_face_id == face.id && matches!(carrier.kind, OffsetFaceRole::Offset))
        else { return Ok(None); };
        if !face.surface.is_affine().or_refuse(KernelStage::Select, "is_affine")? {
            // Admit a conic extrusion, not an arbitrary ruled or fitted wall.
            let surface = &face.surface;
            if surface.degree_u != 1 || surface.degree_v != 2
                || surface.control_points.len() != 2 || surface.control_points[0].len() != 3
            {
                return Ok(None);
            }
            let rows = &surface.control_points;
            let translation = rows[1][0].point().or_refuse(KernelStage::Select, "point")?
                .sub(rows[0][0].point().or_refuse(KernelStage::Select, "point")?);
            for column in 0..3 {
                let a = rows[0][column];
                let b = rows[1][column];
                if a.w <= 0.0 || b.w <= 0.0 || (a.w-b.w).abs() > 1e-12
                    || b.point().or_refuse(KernelStage::Select, "point")?
                        .sub(a.point().or_refuse(KernelStage::Select, "point")?)
                        .sub(translation).length() > scale*1e-9
                {
                    return Ok(None);
                }
            }
        }
        neighbours.push(other);
    }
    Ok((neighbours.len() >= 2).then_some(neighbours))
}

pub(super) fn outside_continued_neighbours(
    point: Vec3,
    neighbours: &[usize],
    carriers: &[Carrier],
    tolerance: f64,
) -> Result<bool, KernelRefusal> {
    for &index in neighbours {
        let face = &carriers[index].solid.shells[0].faces[0];
        let foot = project_point_to_surface(&face.surface, point).or_refuse(KernelStage::Select, "project_point_to_surface")?;
        let normal = face.surface.normal(foot.u, foot.v).or_refuse(KernelStage::Select, "normal")?
            .scale(if face.same_sense { 1.0 } else { -1.0 });
        if point.sub(foot.point).dot(normal) > tolerance {
            return Ok(true);
        }
    }
    Ok(false)
}

/// One sampled station of the junction between `face` and `mate` along
/// their shared edge: both faces' outward normals read at the SAME 3D
/// point, and `face`'s coedge-oriented tangent there.
pub(super) struct JunctionStation {
    pub normal: Vec3,
    pub mate_normal: Vec3,
    pub tangent: Vec3,
}

impl JunctionStation {
    /// Convex when the material dihedral is below π (a box's every edge),
    /// reflex above it (a pocket's internal corner). Sign convention
    /// verified on a box: all edges convex → cross·tangent > 0 with the
    /// coedge-oriented tangent.
    pub fn is_convex(&self) -> bool {
        self.normal.cross(self.mate_normal).dot(self.tangent) > 0.0
    }

    /// tan(θn/2), θn the angle between the two outward normals: the arc
    /// overshoot, per unit offset distance, at which the two faces' offsets
    /// meet past the source rim (1 for a perpendicular join, unbounded as
    /// the join becomes tangential).
    pub fn miter_tan(&self) -> f64 {
        let cos_normals = self.normal.dot(self.mate_normal).clamp(-1.0, 1.0);
        (cos_normals.acos() * 0.5).tan()
    }
}

/// Sample the sharp junction between `face` and `mate` along their shared
/// `edge` at five stations. Smooth stations — the same band
/// `uses_are_tangent` accepts for boundary synchronization — are left out:
/// a tangent join has no miter at all. The crossing angle varies along a
/// curved junction (a cylinder piercing a cone runs from steep to shallow
/// around the quartic rim), which is why callers keep the worst station.
pub(super) fn junction_stations(
    face: &FaceRecord,
    coedge: &CoedgeRecord,
    edge: &EdgeRecord,
    mate: &FaceRecord,
) -> Result<Vec<JunctionStation>, KernelRefusal> {
    let mut stations = Vec::new();
    for fraction in [0.1f64, 0.3, 0.5, 0.7, 0.9] {
        let t_sample = edge.t0 + (edge.t1 - edge.t0) * fraction;
        let step = ((edge.t1 - edge.t0) * 1e-3).max(1e-9);
        let before = edge.curve.evaluate(t_sample - step).or_refuse(KernelStage::Refine, "evaluate")?;
        let after = edge.curve.evaluate(t_sample + step).or_refuse(KernelStage::Refine, "evaluate")?;
        let mut tangent = after.sub(before);
        if tangent.length() <= 1e-12 {
            continue;
        }
        if !coedge.forward {
            tangent = tangent.scale(-1.0);
        }
        // Both normals are taken at the SAME 3D station, located on
        // each face by projection. Reading the two pcurves at equal
        // fractions assumed they share the edge's parameterization,
        // which a blend's end arc on a sphere does not: the normals
        // were then compared at different points of a TANGENT arc,
        // read as a sharp crossing, and the sign came out reflex for
        // two of a corner's three fillets — full-domain rebuilding
        // the corner sphere into a carrier nothing could trim.
        let station = edge.curve.evaluate(t_sample).or_refuse(KernelStage::Refine, "evaluate")?;
        let uv_this = {
            let projection = project_point_to_surface(&face.surface, station).or_refuse(KernelStage::Refine, "project_point_to_surface")?;
            Vec2 {
                x: projection.u,
                y: projection.v,
            }
        };
        let uv_mate = {
            let projection = project_point_to_surface(&mate.surface, station).or_refuse(KernelStage::Refine, "project_point_to_surface")?;
            Vec2 {
                x: projection.u,
                y: projection.v,
            }
        };
        let normal = face_normal(face, uv_this.x, uv_this.y)?;
        let mate_normal = face_normal(mate, uv_mate.x, uv_mate.y)?;
        let cross = normal.cross(mate_normal);
        if cross.length() <= 1e-6 || normal.dot(mate_normal) >= SMOOTH_JUNCTION_COS {
            continue;
        }
        stations.push(JunctionStation {
            normal,
            mate_normal,
            tangent,
        });
    }
    Ok(stations)
}

/// The face that shares `edge_id` with `face`, with its use of that edge.
pub(super) fn junction_mate<'a>(
    faces: &[&'a FaceRecord],
    face: &FaceRecord,
    edge_id: u64,
) -> Option<(&'a FaceRecord, &'a CoedgeRecord)> {
    faces.iter().find_map(|other| {
        if other.id == face.id {
            return None;
        }
        other
            .loops
            .iter()
            .flat_map(|loop_record| &loop_record.coedges)
            .find(|other_coedge| other_coedge.edge_id == edge_id)
            .map(|other_coedge| (*other, other_coedge))
    })
}

/// When `face` meets a neighbour at a REFLEX (concave) edge — the material
/// dihedral exceeds π (a pocket's internal corner: material wraps 270° around
/// the edge) — returns the WORST miter factor tan(θn/2) over samples along
/// its reflex edges, where θn is the angle between the two faces' outward
/// normals. At such an edge this face's offset skin must GROW past the source
/// footprint to reach the neighbour's offset: the offsets meet at arc
/// overshoot d·tan(θn/2) past the source rim (d for a perpendicular join,
/// unbounded as the join becomes tangential), so a flat d-sized extension
/// only covers joins at 90° or steeper. A smooth/tangent join (|n1×n2| ≈ 0)
/// is neither reflex nor convex. `None` = no reflex edge.
pub(super) fn face_reflex_miter_tan(source: &BrepSolid, face: &FaceRecord) -> Result<Option<f64>, KernelRefusal> {
    let edge_by_id = source
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let faces = source
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .collect::<Vec<_>>();
    let mut worst: Option<f64> = None;
    for loop_record in &face.loops {
        for coedge in &loop_record.coedges {
            let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
                continue;
            };
            if edge.degenerate {
                continue;
            }
            let Some((mate, _)) = junction_mate(&faces, face, coedge.edge_id) else {
                continue;
            };
            for station in junction_stations(face, coedge, edge, mate)? {
                if !station.is_convex() {
                    worst = Some(worst.unwrap_or(0.0).max(station.miter_tan()));
                }
            }
        }
    }
    Ok(worst)
}

/// `BREP_OFFSET_REFLEX_PAD_CONVEX_SIDES` (default on; `=0` restores): see
/// [`convex_box_sides`].
pub(super) fn reflex_pad_convex_sides_on() -> bool {
    switch!("BREP_OFFSET_REFLEX_PAD_CONVEX_SIDES", true)
}

/// The sides of `face`'s trim box (u_min, u_max, v_min, v_max) whose line
/// holds only CONVEX rims (at least one): an inward carrier's reflex pad has
/// nothing to reach there, its offset meeting the neighbour's inside the
/// trim. Every other side keeps the pad.
///
/// Cause (a user's stepped bar with a revolved blind bore, shelled through its
/// end cap past 0.697, refused "connector edge left its plane: faces 10 and 19
/// end on two curved rims 1.557 apart"): the bar's side plane has reflex steps
/// at one end, so its carrier was padded 1.5 d on EVERY side, also 1.5 d past
/// its long convex rim along the bar's underside. That sheet's section with
/// the bore wall's offset then crossed the bore wall's whole skin strip (from
/// d 0.623, admitted as a pair from 0.697) and split it along a line off the
/// skin. A side whose rims are all convex has no reach to pad. The caller asks
/// only for a carrier that becomes its trim box's full rectangle, which has
/// the box's room past a reflex rim inside the box.
pub(super) fn convex_box_sides(source: &BrepSolid, face: &FaceRecord, extension: f64) -> Result<[bool; 4], KernelRefusal> {
    let edge_by_id = source.edges.iter().map(|edge| (edge.id, edge)).collect::<HashMap<_, _>>();
    let faces = source.shells.iter().flat_map(|shell| &shell.faces).collect::<Vec<_>>();
    let samples = |coedge: &CoedgeRecord| -> Result<Vec<Vec2>, KernelRefusal> {
        let [t0, t1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        (0..=8)
            .map(|k| {
                let p = coedge.pcurve.evaluate(t0 + (t1 - t0) * k as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
                Ok(Vec2 { x: p.x, y: p.y })
            })
            .collect()
    };
    let mut lo = [f64::INFINITY; 2];
    let mut hi = [f64::NEG_INFINITY; 2];
    for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        for p in samples(coedge)? {
            lo = [lo[0].min(p.x), lo[1].min(p.y)];
            hi = [hi[0].max(p.x), hi[1].max(p.y)];
        }
    }
    let span = [hi[0] - lo[0], hi[1] - lo[1]];
    if !(span[0] > 0.0 && span[1] > 0.0) {
        return Ok([false; 4]);
    }
    // Per side: (rims on its line, all of them convex).
    let mut seen = [false; 4];
    let mut convex = [true; 4];
    for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        let points = samples(coedge)?;
        let on = |axis: usize, line: f64| points.iter().all(|p| ((if axis == 0 { p.x } else { p.y }) - line).abs() <= 1e-6 * span[axis]);
        let lines = [on(0, lo[0]), on(0, hi[0]), on(1, lo[1]), on(1, hi[1])];
        if !lines.iter().any(|hit| *hit) {
            continue;
        }
        let rim_convex = match (edge_by_id.get(&coedge.edge_id), junction_mate(&faces, face, coedge.edge_id)) {
            (Some(edge), Some((mate, _))) if !edge.degenerate => {
                let stations = junction_stations(face, coedge, edge, mate)?;
                !stations.is_empty() && stations.iter().all(JunctionStation::is_convex)
            }
            _ => false,
        };
        for (side, hit) in lines.iter().enumerate() {
            if *hit {
                seen[side] = true;
                convex[side] &= rim_convex;
            }
        }
    }
    // A REFLEX rim inside the box needs its reach (`extension`) past it
    // toward every side its outward normal faces: a side it would overrun
    // keeps the pad (cross review: a step 0.1 in from a convex side, shelled
    // 0.2, reaches past that side). An outward side the probe cannot read
    // keeps every pad.
    let mut reached = [false; 4];
    let inside = |uv: Vec2| -> Result<bool, KernelRefusal> {
        Ok(parameter_point_in_face(face, uv, 1e-9).or_refuse(KernelStage::Refine, "parameter_point_in_face")? == PolygonClass::Inside)
    };
    let probe = 1e-3 * span[0].min(span[1]);
    for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        let reflex = match (edge_by_id.get(&coedge.edge_id), junction_mate(&faces, face, coedge.edge_id)) {
            (Some(edge), Some((mate, _))) if !edge.degenerate => {
                junction_stations(face, coedge, edge, mate)?.iter().any(|station| !station.is_convex())
            }
            _ => false,
        };
        if !reflex {
            continue;
        }
        let points = samples(coedge)?;
        let mut read = false;
        for window in points.windows(3) {
            let (before, at, after) = (window[0], window[1], window[2]);
            let tangent = [(after.x - before.x) / span[0], (after.y - before.y) / span[1]];
            let length = tangent[0].hypot(tangent[1]);
            if !(length > 1e-12) {
                continue;
            }
            let normal = [tangent[1] / length, -tangent[0] / length];
            let scale = span[0].min(span[1]);
            let step = |sign: f64| Vec2 { x: at.x + sign * probe * normal[0] * span[0] / scale, y: at.y + sign * probe * normal[1] * span[1] / scale };
            let outward = match (inside(step(1.0))?, inside(step(-1.0))?) {
                (false, true) => normal,
                (true, false) => [-normal[0], -normal[1]],
                _ => continue,
            };
            read = true;
            let point = face.surface.evaluate(at.x, at.y).or_refuse(KernelStage::Refine, "evaluate")?;
            let rate = |axis: usize| -> Result<f64, KernelRefusal> {
                let h = 1e-6 * span[axis];
                let moved = if axis == 0 { face.surface.evaluate(at.x + h, at.y) } else { face.surface.evaluate(at.x, at.y + h) }
                    .or_refuse(KernelStage::Refine, "evaluate")?;
                Ok(moved.sub(point).length() / h)
            };
            let rooms = [
                (at.x - lo[0]) * rate(0)?,
                (hi[0] - at.x) * rate(0)?,
                (at.y - lo[1]) * rate(1)?,
                (hi[1] - at.y) * rate(1)?,
            ];
            let faces_side = [outward[0] < -1e-3, outward[0] > 1e-3, outward[1] < -1e-3, outward[1] > 1e-3];
            for side in 0..4 {
                if faces_side[side] && rooms[side] < extension {
                    reached[side] = true;
                }
            }
        }
        if !read {
            return Ok([false; 4]);
        }
    }
    os_debug!("convex box sides of face {}: box u [{:.4},{:.4}] v [{:.4},{:.4}] seen {seen:?} convex {convex:?} reached {reached:?}", face.id, lo[0], hi[0], lo[1], hi[1]);
    Ok([0, 1, 2, 3].map(|side| seen[side] && convex[side] && !reached[side]))
}

/// The factor an OUTWARD pad of |d| grows by so a junction whose offsets
/// meet `worst_tan`·d past the source rim (the worst sampled tan(θn/2),
/// `None` when no such junction bounds the pad) lands strictly INSIDE the
/// padded trim: ×1.5 headroom, as the reflex lane's inward extension, and
/// the same ×12 cap (a near-tangential join would ask for an unbounded
/// trim). Joins at 90° or steeper keep the exact |d| pad — every
/// perpendicular lane (a box's grown corner, a bore through a face) closes
/// on the boundary-coincident cut that pad produces, and the 1e-6 band
/// keeps a numerically-perpendicular join on that lane.
pub(super) fn outward_miter_scale(worst_tan: Option<f64>) -> f64 {
    match worst_tan {
        Some(tan) if tan > 1.0 + 1e-6 => (tan * 1.5).min(12.0),
        _ => 1.0,
    }
}

/// `BREP_OFFSET_OPENING_REACH` (default on; `=0` restores): see [`opening_reach_tan`].
pub(super) fn opening_reach_on() -> bool {
    switch!("BREP_OFFSET_OPENING_REACH", true)
}

/// How far, per unit offset, a face's OUTWARD offset must run along the face
/// past its rim on an opening to reach the opening's plane: `−c/√(1 − c²)`
/// with c the cosine between the face's and the opening's outward normals,
/// zero where the face leans away from the opening (c ≥ 0). One at 45°, which
/// the plain extension d already reaches; past that a d extension falls short.
/// Measured on a block whose side leans out 7 over height 6 (40.6° to its top)
/// shelled outward through a top with a slot: the side's carrier stopped at
/// z = 5.892 below the opening plane at 6, the wall cut nothing and the
/// shell refused with open edges (without the slot the planar shell lane
/// built it; with one the imprint pipeline did not).
pub(super) fn opening_reach_tan(station: &JunctionStation) -> f64 {
    let c = station.normal.dot(station.mate_normal).clamp(-1.0, 1.0);
    if c >= 0.0 {
        return 0.0;
    }
    -c / (1.0 - c * c).max(1e-12).sqrt()
}

/// OUTWARD (negative distance) per-side extension of a retained face's
/// carrier: `amount` (= |distance|) across every side of the trim's uv
/// bounding box, EXCEPT a side the face runs along SMOOTHLY into retained
/// neighbours. At a sharp convex junction the two outward offsets separate
/// and meet again past both source rims, so each trim must grow to reach
/// the other (a box's grown corner); across an opening the wall plane cuts
/// the surplus back. At a smooth junction (a plane into its fillet, a
/// fillet's end into the corner blend) the offsets stay joined edge-to-edge,
/// and boundary synchronization pairs the two carriers only when both images
/// of the shared edge coincide — a uniform pad slid the plane's tangent edge
/// 0.6 sideways, no pair was ever made, and the tangent SSI cut nothing.
///
/// A side is smooth when at least one coedge RUNS ALONG it (≥90% of its
/// samples on the side — an edge merely ending there does not count) and
/// every such coedge is a smooth junction with a retained face. Ruled
/// carriers only ever grow along their rulings, so for them this decides
/// the two v-ends; the u sides are read but unused.
///
/// `amount` only reaches the meeting line of a convex junction at 90° or
/// steeper: the two outward offsets meet d·tan(θn/2) past the rim, and a
/// frustum's ACUTE base (material dihedral 90° − α) needs d·tan(45° + α/2)
/// — the cone carrier padded by exactly d stopped 0.13 above the padded
/// base plane, the pair imprint was skipped on bounds, and the cone's
/// bottom rim dangled one-use (the user's 2026-09-07 outward document).
/// So a sharp side grows by `outward_miter_scale` of the worst CONVEX
/// miter among the coedges along it; a side no coedge runs along (a
/// circular outline crosses all four) takes the face-wide worst. Reflex
/// coedges contribute nothing: those offsets cross inside the trims.
pub(super) fn outward_carrier_extension(
    source: &BrepSolid,
    face: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    amount: f64,
) -> Result<crate::CarrierExtension, KernelRefusal> {
    let [u0, u1] = face.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = face.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let edge_by_id = source
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let mut uses: Vec<(Vec<Vec2>, bool, Option<f64>)> = Vec::new();
    let mut low = Vec2 {
        x: f64::INFINITY,
        y: f64::INFINITY,
    };
    let mut high = Vec2 {
        x: f64::NEG_INFINITY,
        y: f64::NEG_INFINITY,
    };
    for coedge in face
        .loops
        .iter()
        .flat_map(|loop_record| &loop_record.coedges)
    {
        if edge_by_id
            .get(&coedge.edge_id)
            .is_some_and(|edge| edge.degenerate)
        {
            continue;
        }
        let [p0, p1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let samples = (0..=24)
            .map(|sample| {
                coedge
                    .pcurve
                    .evaluate(p0 + (p1 - p0) * sample as f64 / 24.0)
                    .map(|uv| Vec2 { x: uv.x, y: uv.y })
                    .or_refuse(KernelStage::Refine, "evaluate")
            })
            .collect::<Result<Vec<_>, KernelRefusal>>()?;
        for uv in &samples {
            low.x = low.x.min(uv.x);
            low.y = low.y.min(uv.y);
            high.x = high.x.max(uv.x);
            high.y = high.y.max(uv.y);
        }
        let raw_mate = junction_mate(source_faces, face, coedge.edge_id);
        // A side running along an OPENING must reach the opening plane, which
        // the offset crosses d·(−c)/√(1 − c²) along the face past the rim, c
        // the cosine between the two outward normals: more than d where the
        // face meets the opening at under 45° (`opening_reach_tan`).
        if opening_reach_on() {
            if let Some((opening, _)) = raw_mate.filter(|(mate, _)| opening_set.contains(&mate.id)) {
                if let Some(edge) = edge_by_id.get(&coedge.edge_id) {
                    let reach = junction_stations(face, coedge, edge, opening)?
                        .iter()
                        .map(opening_reach_tan)
                        .fold(None, |worst: Option<f64>, tan| Some(worst.unwrap_or(0.0).max(tan)));
                    uses.push((samples, false, reach));
                    continue;
                }
            }
        }
        let mate = raw_mate.filter(|(mate, _)| !opening_set.contains(&mate.id));
        let (smooth, convex_tan) = match mate {
            Some((mate, mate_use)) => {
                let smooth = uses_are_tangent(face, coedge, mate, mate_use)?;
                let convex_tan = match edge_by_id.get(&coedge.edge_id) {
                    Some(edge) if !smooth => junction_stations(face, coedge, edge, mate)?
                        .iter()
                        .filter(|station| station.is_convex())
                        .map(JunctionStation::miter_tan)
                        .fold(None, |worst: Option<f64>, tan| {
                            Some(worst.unwrap_or(0.0).max(tan))
                        }),
                    _ => None,
                };
                (smooth, convex_tan)
            }
            None => (false, None),
        };
        uses.push((samples, smooth, convex_tan));
    }
    if uses.is_empty() || !low.x.is_finite() || !high.x.is_finite() {
        return Ok(crate::CarrierExtension::uniform(amount));
    }
    let worst_of = |first: Option<f64>, tan: Option<f64>| -> Option<f64> {
        match (first, tan) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (a, b) => a.or(b),
        }
    };
    let face_worst = uses.iter().fold(None, |worst, (_, _, convex_tan)| {
        worst_of(worst, *convex_tan)
    });
    let side = |axis: fn(&Vec2) -> f64, value: f64, span: f64| -> f64 {
        let band = (span.abs() * 1e-5).max(1e-9);
        let mut along = 0usize;
        let mut smooth_along = 0usize;
        let mut worst_along: Option<f64> = None;
        for (samples, smooth, convex_tan) in &uses {
            let on = samples
                .iter()
                .filter(|uv| (axis(uv) - value).abs() <= band)
                .count();
            if on * 10 >= samples.len() * 9 {
                along += 1;
                if *smooth {
                    smooth_along += 1;
                }
                worst_along = worst_of(worst_along, *convex_tan);
            }
        }
        if along > 0 && along == smooth_along {
            return 0.0;
        }
        let worst = if along > 0 { worst_along } else { face_worst };
        amount * outward_miter_scale(worst)
    };
    Ok(crate::CarrierExtension {
        u_min: side(|uv| uv.x, low.x, u1 - u0),
        u_max: side(|uv| uv.x, high.x, u1 - u0),
        v_min: side(|uv| uv.y, low.y, v1 - v0),
        v_max: side(|uv| uv.y, high.y, v1 - v0),
    })
}

/// OUTWARD opening walls: how far the opening plane's uniform pad must
/// reach so the wall meets the offset of every retained neighbour where
/// that offset crosses the plane. The wall is the opening face's OWN plane
/// (not an offset), and a neighbour joined to it at material dihedral θ has
/// its outward offset cross the plane d/sin θ past the source rim — d for
/// a perpendicular join, d/cos α for a frustum narrowing toward the
/// opening: padded by exactly d the wall stopped 0.013 short of the offset
/// cone's section, the pair imprint cut nothing, and both the wall outline
/// and the cone carrier's top end dangled one-use (the user's 2026-09-07
/// outward document). Only CONVEX joins count — a reflex neighbour's
/// offset crosses the plane inside the opening's own footprint — and the
/// worst station goes through `outward_miter_scale`'s headroom and cap,
/// so perpendicular openings keep their exact d pad.
pub(super) fn outward_wall_pad(
    source: &BrepSolid,
    opening: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    amount: f64,
) -> Result<f64, KernelRefusal> {
    let (worst, _) =
        opening_wall_extension_factor(source, opening, source_faces, opening_set, true)?;
    Ok(amount * outward_miter_scale(worst))
}

/// [`outward_wall_pad`] per outline EDGE: each edge padded for its OWN
/// neighbour (`d/sin θ` through `outward_miter_scale`), not for the worst
/// junction of the whole outline. A slot 3 wide through the top of a block
/// whose far side leans out (the drafted junction's pad ≈ 1.94) had its own
/// edges, which need only d, offset by 1.94: the notch closed and the outline
/// offset refused. Edges with no convex junction (a smooth or reflex one, or
/// none) take `amount`.
///
/// The caller adds a clearance to every edge when these differ: padded by
/// exactly d beside an edge padded more, a perpendicular edge's wall boundary
/// lands ON its neighbour's offset section and the imprint drops that section
/// as boundary.
pub(super) fn outward_wall_pads_per_edge(
    source: &BrepSolid,
    opening: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    amount: f64,
) -> Result<HashMap<u64, f64>, KernelRefusal> {
    let edge_by_id = source.edges.iter().map(|edge| (edge.id, edge)).collect::<HashMap<_, _>>();
    let mut pads = HashMap::default();
    for coedge in opening.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        let Some(edge) = edge_by_id.get(&coedge.edge_id) else { continue };
        let mut worst: Option<f64> = None;
        if !edge.degenerate {
            if let Some((mate, _)) = junction_mate(source_faces, opening, coedge.edge_id)
                .filter(|(mate, _)| !opening_set.contains(&mate.id))
            {
                for station in junction_stations(opening, coedge, edge, mate)? {
                    if !station.is_convex() {
                        continue;
                    }
                    let sin_dihedral = station.normal.cross(station.mate_normal).length();
                    if sin_dihedral <= 1e-6 {
                        continue;
                    }
                    worst = Some(worst.unwrap_or(0.0).max(1.0 / sin_dihedral));
                }
            }
        }
        pads.insert(coedge.edge_id, amount * outward_miter_scale(worst));
    }
    Ok(pads)
}

/// An inward offset at a REFLEX opening rim crosses beyond the original
/// opening by d/sin(theta). Grow its construction plane past that intersection,
/// including perpendicular rims, so the cut is interior to the wall carrier.
/// Convex-only openings retain their original trims. As for the offset
/// carriers, cap the extension at 12d near tangency.
pub(super) fn inward_wall_pad(
    source: &BrepSolid,
    opening: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    amount: f64,
) -> Result<Option<(f64, HashSet<u64>)>, KernelRefusal> {
    let (worst, neighbors) =
        opening_wall_extension_factor(source, opening, source_faces, opening_set, false)?;
    Ok(worst.map(|scale| (amount * (scale * 1.5).min(12.0), neighbors)))
}

fn opening_wall_extension_factor(
    source: &BrepSolid,
    opening: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    convex: bool,
) -> Result<(Option<f64>, HashSet<u64>), KernelRefusal> {
    let edge_by_id = source
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let mut worst: Option<f64> = None;
    let mut neighbors = HashSet::default();
    for coedge in opening
        .loops
        .iter()
        .flat_map(|loop_record| &loop_record.coedges)
    {
        let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        let Some((mate, _)) = junction_mate(source_faces, opening, coedge.edge_id)
            .filter(|(mate, _)| !opening_set.contains(&mate.id))
        else {
            continue;
        };
        for station in junction_stations(opening, coedge, edge, mate)? {
            if station.is_convex() != convex {
                continue;
            }
            let sin_dihedral = station.normal.cross(station.mate_normal).length();
            if sin_dihedral <= 1e-6 {
                continue;
            }
            neighbors.insert(mate.id);
            worst = Some(worst.unwrap_or(0.0).max(1.0 / sin_dihedral));
        }
    }
    Ok((worst, neighbors))
}

/// A curved opening face whose surface is RULED along v — a degree-1 net with
/// two control rows in v and at least three in u, the lateral face every
/// revolved or swept straight profile edge makes (a cone, a cylinder) — over a
/// single loop. An outward shell builds such an opening's wall by
/// [`extended_ruled_wall`].
pub(super) fn ruled_opening(face: &FaceRecord) -> Result<bool, KernelRefusal> {
    let surface = &face.surface;
    Ok(face.loops.len() == 1
        && !surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")?
        && surface.degree_v == 1
        && surface.control_points.len() >= 3
        && surface.control_points.iter().all(|row| row.len() == 2))
}

/// The OUTWARD wall of a ruled opening face: the face's own surface continued
/// past every open side by `pad`, as one face over the whole continuation.
///
/// A planar opening's wall is its plane padded on all four sides, and the pad
/// on the sides it shares with other openings is not decoration. A wall that
/// stops exactly on an adjacent opening's plane meets that plane along its own
/// BOUNDARY, and the imprint rejects a section lying on a face boundary that is
/// not a seam ("invalid-boundary"): measured on the torus wedge with the cone
/// grown only along its rulings, both caps lost the chord's section that way and
/// shredded into 57 fragments each. So the ruled wall grows along u as well.
///
/// The continuation is `NurbsSurface::extend_natural` — the analytic
/// continuation of each terminal Bézier span in homogeneous coordinates, so a
/// cone stays the same cone and a circle the same circle — followed by an AFFINE
/// re-mapping of both knot vectors back onto the original domain. The face's
/// cloned pcurves therefore bound the whole extended sheet, exactly as a padded
/// plane's cloned trim bounds the grown outline. That is only the intended wall
/// when the trim IS the whole face, so anything else declines. Each side's
/// parameter increment is sized from the boundary's own speed and then measured:
/// every station along the new boundary must lie as far from the old one as
/// the side asked. A side asks for `pad` unless that would outgrow the surface
/// it continues (`MAXIMUM_GROWTH_RATIO`), and then for just under the limit.
///
/// The inner `Err` carries the reason the construction does not apply, which
/// the shell refuses with. A closed direction has no sides to grow and is left
/// as it is.
pub(super) fn extended_ruled_wall(
    source: &BrepSolid,
    face: &FaceRecord,
    pad: f64,
    tolerance: f64,
) -> Result<Result<RuledWall, String>, KernelRefusal> {
    use crate::{NurbsSurface, SurfaceSide};
    let surface = &face.surface;
    let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let loops = face
        .loops
        .iter()
        .map(|record| {
            record
                .coedges
                .iter()
                .map(|coedge| coedge.pcurve.clone())
                .collect::<Vec<_>>()
        })
        .collect::<Vec<_>>();
    if !crate::thicken::band::whole_face(&loops, [u0, u1], [v0, v1])? {
        return Ok(Err("the opening's trim is not the whole face".into()));
    }
    let mut wall = standalone_face(source, face.id)?;
    if wall.edges.iter().any(|edge| edge.degenerate) {
        return Ok(Err("the opening has a degenerate edge".into()));
    }
    let (closed_u, closed_v) = surface.closed_directions().or_refuse(KernelStage::Refine, "closed_directions")?;
    const STATIONS: usize = 8;
    // The largest distance, over stations across the side, between a point on
    // the old boundary and the point `delta` past it: the side's growth.
    let side_growth = |grown: &NurbsSurface, side: SurfaceSide, delta: f64| -> Result<f64, KernelRefusal> {
        let mut least = f64::INFINITY;
        for index in 0..=STATIONS {
            let fraction = index as f64 / STATIONS as f64;
            let (old, new) = match side {
                SurfaceSide::UMin | SurfaceSide::UMax => {
                    let v = v0 + (v1 - v0) * fraction;
                    let u = if matches!(side, SurfaceSide::UMin) { u0 } else { u1 };
                    let step = if matches!(side, SurfaceSide::UMin) { -delta } else { delta };
                    ((u, v), (u + step, v))
                }
                SurfaceSide::VMin | SurfaceSide::VMax => {
                    let u = u0 + (u1 - u0) * fraction;
                    let v = if matches!(side, SurfaceSide::VMin) { v0 } else { v1 };
                    let step = if matches!(side, SurfaceSide::VMin) { -delta } else { delta };
                    ((u, v), (u, v + step))
                }
            };
            let from = grown.evaluate(old.0, old.1).or_refuse(KernelStage::Refine, "evaluate")?;
            let to = grown.evaluate(new.0, new.1).or_refuse(KernelStage::Refine, "evaluate")?;
            least = least.min(to.sub(from).length());
        }
        Ok(least)
    };
    let mut grown = surface.clone();
    let mut deltas = [0.0f64; 4];
    let mut reached = [0.0f64; 4];
    for (slot, side) in [
        SurfaceSide::UMin,
        SurfaceSide::UMax,
        SurfaceSide::VMin,
        SurfaceSide::VMax,
    ]
    .into_iter()
    .enumerate()
    {
        if (side.is_u() && closed_u) || (!side.is_u() && closed_v) {
            continue;
        }
        // First guess from the boundary's speed, then measured: a chord of a
        // continued arc is shorter than its parameter speed says.
        let mut speed = f64::INFINITY;
        for index in 0..=STATIONS {
            let fraction = index as f64 / STATIONS as f64;
            let (u, v) = match side {
                SurfaceSide::UMin => (u0, v0 + (v1 - v0) * fraction),
                SurfaceSide::UMax => (u1, v0 + (v1 - v0) * fraction),
                SurfaceSide::VMin => (u0 + (u1 - u0) * fraction, v0),
                SurfaceSide::VMax => (u0 + (u1 - u0) * fraction, v1),
            };
            let derivatives = surface.derivatives(u, v, 1).or_refuse(KernelStage::Refine, "derivatives")?;
            let along = if side.is_u() { derivatives[1][0] } else { derivatives[0][1] };
            speed = speed.min(along.length());
        }
        if !(speed > 0.0) {
            return Ok(Err(format!("the opening's {side:?} side has no speed to grow along")));
        }
        let mut delta = pad / speed;
        // What this side is asked to reach. It shrinks only where the
        // continuation would outgrow the surface it continues
        // (`MAXIMUM_GROWTH_RATIO`): the pad carries the plane's miter headroom,
        // and a wall reaching less far than the pad but past the grown offset
        // still closes. One that falls short leaves the rim open, and the shell
        // refuses downstream rather than building.
        let mut reach = pad;
        let mut attempt = None;
        for _ in 0..8 {
            let candidate = match grown.extend_natural(side, delta) {
                Ok(candidate) => candidate,
                Err(crate::ExtendRefusal::ExcessiveGrowth { ratio, limit }) if ratio > limit => {
                    let shrink = limit / ratio * 0.95;
                    reach *= shrink;
                    delta *= shrink;
                    continue;
                }
                Err(refusal) => {
                    return Ok(Err(format!(
                        "the opening cannot be continued past its {side:?} side by {reach:.6}: {refusal}"
                    )));
                }
            };
            let growth = side_growth(&candidate, side, delta)?;
            if growth >= reach * (1.0 - 1e-9) {
                attempt = Some((candidate, growth));
                break;
            }
            delta *= (reach / growth.max(reach * 1e-3)) * 1.05;
        }
        let Some((candidate, growth)) = attempt else {
            return Ok(Err(format!(
                "the opening's {side:?} side does not reach {reach:.6} along its continuation"
            )));
        };
        reached[slot] = growth;
        grown = candidate;
        deltas[slot] = delta;
    }
    // Back onto the original domain, affinely: the extended [u0 − δ, u1 + δ]
    // becomes [u0, u1], so the unchanged pcurves bound the whole continuation.
    let remap = |knots: &[f64], low: f64, high: f64, start: f64, end: f64| -> Vec<f64> {
        knots
            .iter()
            .map(|knot| start + (knot - low) * (end - start) / (high - low))
            .collect()
    };
    let surface = NurbsSurface::new(
        grown.degree_u,
        grown.degree_v,
        remap(&grown.knots_u, u0 - deltas[0], u1 + deltas[1], u0, u1),
        remap(&grown.knots_v, v0 - deltas[2], v1 + deltas[3], v0, v1),
        grown.control_points.clone(),
    ).or_refuse(KernelStage::Refine, "new")?;
    // Every edge and vertex is the image of the same pcurves on the grown
    // sheet. An edge runs from its start vertex to its end; a pcurve runs in
    // its coedge's direction, which is the edge's exactly when `forward`.
    let wall_face = &mut wall.shells[0].faces[0];
    wall_face.surface = surface.clone();
    let uses = wall_face
        .loops
        .iter()
        .flat_map(|record| &record.coedges)
        .cloned()
        .collect::<Vec<_>>();
    for edge in &mut wall.edges {
        let Some(coedge) = uses.iter().find(|coedge| coedge.edge_id == edge.id) else {
            continue;
        };
        let image = crate::image_curve(&surface, &coedge.pcurve, tolerance, "offset_shell ruled wall").or_refuse(KernelStage::Refine, "image_curve")?;
        let (mut first, mut last) = (image.t0, image.t1);
        if !coedge.forward {
            std::mem::swap(&mut first, &mut last);
        }
        let mut curve = image.curve;
        if first > last {
            let [start, end] = curve.domain().or_refuse(KernelStage::Refine, "domain")?;
            curve = curve.reversed().or_refuse(KernelStage::Refine, "reversed")?;
            first = start + end - first;
            last = start + end - last;
        }
        let (start_point, end_point) = (curve.evaluate(first).or_refuse(KernelStage::Refine, "evaluate")?, curve.evaluate(last).or_refuse(KernelStage::Refine, "evaluate")?);
        for vertex in &mut wall.vertices {
            if vertex.id == edge.start_vertex_id {
                vertex.point = start_point;
            } else if vertex.id == edge.end_vertex_id {
                vertex.point = end_point;
            }
        }
        edge.curve = curve;
        edge.t0 = first;
        edge.t1 = last;
    }
    Ok(Ok(RuledWall { solid: wall, reached }))
}

/// A ruled opening's extended wall, and how far each side (u low, u high, v
/// low, v high) actually reaches — 0 for a closed direction.
pub(super) struct RuledWall {
    pub solid: BrepSolid,
    pub reached: [f64; 4],
}

/// The worst fold factor of a retained face's OUTWARD offset over its trim,
/// when it reaches the collapse factor: a fold the carve's own probe did not
/// see.
///
/// The carve lane reads a face through `ScanBudget::SHELL_FACE`, a coverage
/// budget, and acts only on samples it finds collapsed. A fold band narrower
/// than that grid is invisible to it, and the face is then built whole. Measured
/// on the torus wedge grown by 1.001, whose offset folds across its axis over a
/// band 2.9° wide: 0 of 448 samples collapsed, and once the chord cone's wall
/// reached the grown offset the pipeline built a valid single shell holding the
/// REFLECTED lemon's witness beyond the axis, which the answer leaves out. The
/// same torus with a knot inserted — identical geometry that no longer reads as
/// a revolution — built that solid through `offset_shell` too, because the
/// revolved-wedge lane declines a carrier it cannot recognize.
///
/// So this asks the same regularity question with the SAME field the carve
/// reads (`fold_sample_at`, the per-direction area factor `1 − δ·κ`), densely
/// and with refinement toward the worst node, which is where a band's minimum
/// is. The factor is `1 − grow` at the torus's inner equator, so the tangent
/// onset reads zero and refuses too. A caller asks only about faces the carve
/// did not carve and the collapse probe did not omit: a fold the carve DID see
/// is the carve's to build or refuse (the conic crater grown outward crosses its
/// axis near the apex, is carved, and reads its exact volume).
pub fn outward_fold_the_carve_missed(
    face: &FaceRecord,
    distance: f64,
) -> Result<Option<crate::offset_regularity::FoldSample>, KernelRefusal> {
    let enabled = !brep_geometry::env_read::var("BREP_OFFSET_SPHERE_FOLD_CERT")
        .is_ok_and(|value| value == "0" || value == "off");
    outward_fold_the_carve_missed_with_certificate(face, distance, enabled)
}

/// A recognized sphere has a constant signed radius factor over its entire
/// support, including chart poles. Re-recognize the current net: public
/// control edits may have left the ordinary analytic cache populated.
/// This only certifies absence of a fold; construction and acceptance remain
/// unchanged. Every other carrier, and a sphere at its collapse bar, takes
/// the original dense hunt and minimum polishing below.
pub fn regular_outward_sphere(face: &FaceRecord, distance: f64) -> Result<bool, KernelRefusal> {
    if !distance.is_finite() || distance >= 0.0 {
        return Ok(false);
    }
    let geometry = crate::analytic_surface::recognize(&face.surface)
        .and_then(|shape| shape.sphere_geometry());
    let Some((center, radius)) = geometry else { return Ok(false); };
    if !radius.is_finite() || radius <= 0.0 {
        return Ok(false);
    }
    let [u0, u1] = face.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = face.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let (u, v) = ((u0 + u1) * 0.5, (v0 + v1) * 0.5);
    let radial = face.surface.evaluate(u, v).or_refuse(KernelStage::Refine, "evaluate")?.sub(center);
    let normal = face.surface.normal(u, v).or_refuse(KernelStage::Refine, "normal")?;
    let sense = if face.same_sense { 1.0 } else { -1.0 };
    let alignment = sense * normal.dot(radial) / radius;
    if !alignment.is_finite() || alignment.abs() < 0.5 {
        return Ok(false);
    }
    let factor = 1.0 - distance * alignment.signum() / radius;
    Ok(factor.is_finite() && factor > COLLAPSE_FACTOR)
}

/// [`regular_outward_sphere`]'s twin for a CYLINDER — a full or partial
/// revolution of a straight generatrix parallel to its axis, re-recognized
/// from the current net. Its principal curvatures are `±1/r` around the axis
/// and `0` along it, both constant over the whole support, so the offset is
/// regular everywhere exactly when the circumferential factor
/// `1 − distance · sign / r` clears `COLLAPSE_FACTOR` — the same expression
/// the sphere certificate reads, for its one curved direction. The dense hunt
/// below scans that constant field over the trim; this answers it once.
/// Lane O, 2026-10-28: the filleted box's outward offset hunted its r = 1
/// fillet for 1.6 ms per attempt (`D1_offset_filleted_box_out_half`). Every
/// other carrier, and a cylinder at its collapse bar, takes the hunt.
pub fn regular_outward_cylinder(face: &FaceRecord, distance: f64) -> Result<bool, KernelRefusal> {
    if !distance.is_finite() || distance >= 0.0 {
        return Ok(false);
    }
    let Some(shape) = crate::analytic_surface::recognize(&face.surface) else { return Ok(false); };
    let (frame, radius) = match &shape {
        crate::AnalyticSurface::RuledRevolution { frame, rho0, rho1, .. } => {
            let scale = rho0.abs().max(rho1.abs()).max(1.0);
            if (rho0 - rho1).abs() > 1e-9 * scale {
                return Ok(false);
            }
            (frame.clone(), 0.5 * (rho0 + rho1))
        }
        crate::AnalyticSurface::Revolution { frame, generatrix, .. } => {
            if generatrix.degree != 1 || generatrix.control_points.len() != 2 {
                return Ok(false);
            }
            let [first, second] = [generatrix.control_points[0], generatrix.control_points[1]];
            if first.w <= 0.0 || (first.w - second.w).abs() > 1e-12 * first.w {
                return Ok(false);
            }
            let (Ok(a), Ok(b)) = (first.point(), second.point()) else { return Ok(false); };
            let radial = |point: Vec3| {
                let offset = point.sub(frame.origin);
                offset.sub(frame.axis.scale(offset.dot(frame.axis))).length()
            };
            let (ra, rb) = (radial(a), radial(b));
            let scale = ra.max(rb).max(1.0);
            if (ra - rb).abs() > 1e-9 * scale {
                return Ok(false);
            }
            (frame.clone(), 0.5 * (ra + rb))
        }
        _ => return Ok(false),
    };
    if !radius.is_finite() || radius <= 0.0 {
        return Ok(false);
    }
    let [u0, u1] = face.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = face.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let (u, v) = ((u0 + u1) * 0.5, (v0 + v1) * 0.5);
    let point = face.surface.evaluate(u, v).or_refuse(KernelStage::Refine, "evaluate")?;
    let offset = point.sub(frame.origin);
    let radial = offset.sub(frame.axis.scale(offset.dot(frame.axis)));
    let normal = face.surface.normal(u, v).or_refuse(KernelStage::Refine, "normal")?;
    let sense = if face.same_sense { 1.0 } else { -1.0 };
    let alignment = sense * normal.dot(radial) / radius;
    if !alignment.is_finite() || alignment.abs() < 0.5 {
        return Ok(false);
    }
    let factor = 1.0 - distance * alignment.signum() / radius;
    Ok(factor.is_finite() && factor > COLLAPSE_FACTOR)
}

pub fn outward_fold_the_carve_missed_with_certificate(
    face: &FaceRecord,
    distance: f64,
    enabled: bool,
) -> Result<Option<crate::offset_regularity::FoldSample>, KernelRefusal> {
    use crate::offset_regularity::{fold_sample_at, least_fold_factor, TrimRegion};
    if distance >= 0.0 || face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        return Ok(None);
    }
    if enabled && regular_outward_sphere(face, distance)? {
        return Ok(None);
    }
    if enabled && regular_outward_cylinder(face, distance)? {
        return Ok(None);
    }
    let region = TrimRegion::from_face(face)?;
    let displacement = [shell_displacement(face, distance)];
    // The census's own reading of the face (grid, rim, refinement, descent and
    // certainty step), at this hunt's denser budget. Its `bound` is not acted
    // on: this guard refuses a fold it FINDS, and an uncertain reading near a
    // locus is the normal case; the polish below walks to the minimum instead.
    let reading = least_fold_factor(face, &displacement, COLLAPSE_FACTOR, UNSEEN_FOLD_BUDGET)?;
    let Some(mut worst) = reading.least else {
        return Ok(None);
    };
    // The scan's refinement stops at a fixed depth, which leaves a smooth
    // minimum a few 1e-6 above its value — enough to read the tangent onset,
    // whose minimum IS zero, as regular. Polish to the minimum itself, one
    // coordinate at a time, on the same field.
    let [u_low, u_high, v_low, v_high] = region.bounds();
    let mut radius = [(u_high - u_low) / 64.0, (v_high - v_low) / 64.0];
    let ratio = 0.5 * (5f64.sqrt() - 1.0);
    for _ in 0..6 {
        for along_u in [true, false] {
            let (centre, low, high, reach) = if along_u {
                (worst.u, u_low, u_high, radius[0])
            } else {
                (worst.v, v_low, v_high, radius[1])
            };
            let sample = |t: f64| {
                let (u, v) = if along_u { (t, worst.v) } else { (worst.u, t) };
                region
                    .contains(u, v)
                    .then(|| fold_sample_at(&face.surface, u, v, &displacement))
                    .flatten()
            };
            let (mut a, mut b) = ((centre - reach).max(low), (centre + reach).min(high));
            for _ in 0..48 {
                let (c, d) = (b - ratio * (b - a), a + ratio * (b - a));
                match (sample(c), sample(d)) {
                    (Some(first), Some(second)) if first.factor < second.factor => b = d,
                    (Some(_), Some(_)) => a = c,
                    _ => break,
                }
            }
            if let Some(polished) = sample(0.5 * (a + b)) {
                if polished.factor < worst.factor {
                    worst = polished;
                }
            }
        }
        radius = [radius[0] * 0.5, radius[1] * 0.5];
    }
    Ok((worst.factor <= COLLAPSE_FACTOR).then_some(worst))
}

/// A fold hunt over one face: the sheet gate's density per span, a coverage cap
/// between the shell probe's and the sheet gate's, and the refinement that
/// walks to the minimum a band's thinness would otherwise hide.
const UNSEEN_FOLD_BUDGET: crate::offset_regularity::ScanBudget =
    crate::offset_regularity::ScanBudget {
        per_span: 9,
        steps_per_distance: 2.0,
        max_nodes: 4096,
        refine: true,
    };

/// How far an INWARD offset carrier must grow along its rulings to reach the
/// PLANAR opening its source face meets, and at which v end: `Some((at_v_max,
/// reach))`.
///
/// An inward offset moves the skin into the material, so the offset image of
/// the rim the opening shares lies short of the opening plane: a frustum's
/// r 2 → 1 h 4 shelled by 0.4 has its offset rim at z = 3.903 against an
/// opening at z = 4. The carrier and the opening wall are then genuinely
/// disjoint, their pair is skipped on bounds, nothing cuts the skin at the
/// plane, and the rim was left orphaned for the ruled cork weld (retired with
/// this change), which ends the wall BELOW the plane it opens. The opening plane truncates
/// the offset skin it opens, so the carrier is grown until it crosses that
/// plane and the ordinary imprint cuts it back exactly.
///
/// The reach is measured, not assumed: for each station on the shared rim, the
/// offset image is walked along the carrier's own ruling until it meets the
/// plane, and the worst station wins. A ruling parallel to the plane never
/// meets it and declines.
pub(super) fn fallshort_opening_reach(
    source: &BrepSolid,
    face: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    distance: f64,
) -> Result<Option<(bool, f64)>, KernelRefusal> {
    if distance <= 0.0 || face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        return Ok(None);
    }
    let surface = &face.surface;
    // Ruled along v is what `offset_surface`'s ruled extension can grow.
    if surface.degree_v != 1 || surface.control_points.iter().any(|row| row.len() != 2) {
        return Ok(None);
    }
    let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let edge_by_id = source
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let offsets = face_offsets(face);
    let mut best: Option<(bool, f64)> = None;
    for coedge in face.loops.iter().flat_map(|record| &record.coedges) {
        let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        // The opening this rim is shared with, and its plane.
        let Some((opening, _)) = junction_mate(source_faces, face, coedge.edge_id)
            .filter(|(mate, _)| opening_set.contains(&mate.id))
        else {
            continue;
        };
        if !surface_is_planar(&opening.surface, 1e-6 * crate::solid_scale(source).max(1.0))? {
            continue;
        }
        let [ou0, ou1] = opening.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
        let [ov0, ov1] = opening.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
        let (ou, ov) = ((ou0 + ou1) * 0.5, (ov0 + ov1) * 0.5);
        let plane_point = opening.surface.evaluate(ou, ov).or_refuse(KernelStage::Refine, "evaluate")?;
        // A pole or an apex has no readable normal, and neither has an offset
        // ruling to walk: such a station is skipped, not refused.
        let Ok(plane_normal) = face_normal(opening, ou, ov) else {
            continue;
        };
        let [p0, p1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        for index in 0..=8 {
            let uv = coedge.pcurve.evaluate(p0 + (p1 - p0) * index as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
            // Which v end of the trim this rim sits at, and the ruling that
            // leaves the trim there.
            let at_v_max = (uv.y - v1).abs() < (uv.y - v0).abs();
            let u = uv.x.clamp(u0, u1);
            let (near, far) = if at_v_max { (v0, v1) } else { (v1, v0) };
            let image = |v: f64| offsets.at(u, v, -distance).map(|sample| sample.point).ok();
            let (Some(from), Some(to)) = (image(near), image(far)) else {
                continue;
            };
            let ruling = to.sub(from);
            let length = ruling.length();
            if length <= 1e-12 {
                continue;
            }
            let direction = ruling.scale(1.0 / length);
            let denominator = direction.dot(plane_normal);
            if denominator.abs() <= 1e-9 {
                continue;
            }
            // How far past the rim's own image the plane is, along the ruling.
            let reach = plane_point.sub(to).dot(plane_normal) / denominator;
            if reach <= 0.0 {
                continue;
            }
            if best.is_none_or(|(_, worst)| reach > worst) {
                best = Some((at_v_max, reach));
            }
        }
    }
    Ok(best)
}

/// Grow an inward affine carrier past a planar opening. Translating an
/// oblique plane also translates its rim off the opening: a 45-degree
/// chamfer offset by d stops d/sqrt(2) short. Its skin must continue along
/// the plane until the opening can imprint it, just as a ruled carrier does.
/// Return the uniform control-net extension needed along either plane axis.
pub(super) fn planar_opening_reach(
    face: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    distance: f64,
) -> Result<Option<f64>, KernelRefusal> {
    if distance <= 0.0 || !face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        return Ok(None);
    }
    let surface = &face.surface;
    let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let normal = face_normal(face, (u0 + u1) * 0.5, (v0 + v1) * 0.5)?;
    let origin = surface.evaluate(u0, v0).or_refuse(KernelStage::Refine, "evaluate")?;
    let axis_u = surface.evaluate(u1, v0).or_refuse(KernelStage::Refine, "evaluate")?
        .sub(origin).normalized().or_refuse(KernelStage::Refine, "normalized")?;
    let axis_v = surface.evaluate(u0, v1).or_refuse(KernelStage::Refine, "evaluate")?
        .sub(origin).normalized().or_refuse(KernelStage::Refine, "normalized")?;
    let skew = axis_u.dot(axis_v);
    let determinant = 1.0 - skew * skew;
    if determinant <= 1e-12 {
        return Ok(None);
    }
    let mut best = 0.0f64;
    for coedge in face.loops.iter().flat_map(|wire| &wire.coedges) {
        let Some((opening, mate)) = junction_mate(source_faces, face, coedge.edge_id)
            .filter(|(mate, _)| opening_set.contains(&mate.id))
        else { continue; };
        if !surface_is_planar(&opening.surface, 1e-7)? {
            continue;
        }
        let [t0, t1] = mate.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let uv = mate.pcurve.evaluate((t0 + t1) * 0.5).or_refuse(KernelStage::Refine, "evaluate")?;
        let opening_normal = face_normal(opening, uv.x, uv.y)?;
        let cosine = normal.dot(opening_normal);
        // Perpendicular faces keep their rim on the opening; a negative
        // cosine moves it through the opening already. Parallel supports
        // have no finite intersection line to extend to.
        let sine_squared = 1.0 - cosine * cosine;
        if cosine <= 1e-9 || sine_squared <= 1e-12 {
            continue;
        }
        let travel = opening_normal.sub(normal.scale(cosine))
            .scale(distance * cosine / sine_squared);
        // Resolve travel in the carrier's own axes, which need not be
        // orthogonal. The plane extender measures each side in world units.
        let along_u = (travel.dot(axis_u) - skew * travel.dot(axis_v)) / determinant;
        let along_v = (travel.dot(axis_v) - skew * travel.dot(axis_u)) / determinant;
        best = best.max(along_u.abs()).max(along_v.abs());
    }
    Ok((best > 0.0).then_some(best))
}

/// A retained face whose INWARD offset skin stops short of a CURVED opening it
/// meets: `Some((opening face, the gap))`.
///
/// The planar case is grown to reach ([`fallshort_opening_reach`]). A curved
/// opening has no such construction: the wall would have to be the part of that
/// face between its rim and the offset skin's section with it, and nothing
/// builds that section when the skin never arrives. Left alone the pipeline
/// closes the cavity with whatever the completion reaches for — measured on the
/// hemisphere cup shelled through its DOME by 0.4, a valid single shell of
/// 16.788671 against 18.164 for the operation's own definition (a 400³ grid
/// integral of "the source less every point farther than d from a retained
/// face"), 7.6% short. That is refused by name instead.
///
/// SHORT is a signed reading: the rim's offset image lies on the MATERIAL side
/// of the opening (the cup's cylinder skin ends 0.4 inside its dome). An image
/// on the void side is the opposite case — the skin has already crossed the
/// opening — and the skin meets it where it comes back through, which the
/// ordinary wall imprint cuts. The reported 2026-10-12 sphere boss, filleted
/// onto a cylinder that was then subtracted again by the same cylinder, is
/// one: the fillet is TANGENT to the concave opening along their shared rim,
/// so its inward image sits exactly d past the opening (r = 4.9 inside the
/// cut), and an unsigned gap of exactly d refused a shell the pipeline builds.
pub(super) fn offset_falls_short_of_curved_opening(
    source: &BrepSolid,
    face: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    distance: f64,
) -> Result<Option<(u64, f64)>, KernelRefusal> {
    if distance <= 0.0 {
        return Ok(None);
    }
    let band = 2e-3f64.max(crate::solid_scale(source) * 5e-5);
    let edge_by_id = source
        .edges
        .iter()
        .map(|edge| (edge.id, edge))
        .collect::<HashMap<_, _>>();
    let offsets = face_offsets(face);
    let mut worst: Option<(u64, f64)> = None;
    for coedge in face.loops.iter().flat_map(|record| &record.coedges) {
        let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        let Some((opening, _)) = junction_mate(source_faces, face, coedge.edge_id)
            .filter(|(mate, _)| opening_set.contains(&mate.id))
        else {
            continue;
        };
        // GEOMETRIC planarity: a disk from a revolve is a rational patch lying
        // in a plane, and `is_affine` reads the net, not the geometry.
        if surface_is_planar(&opening.surface, band)? {
            continue;
        }
        let [p0, p1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        for index in 0..=8 {
            let uv = coedge.pcurve.evaluate(p0 + (p1 - p0) * index as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
            let Ok(image) = offsets.at(uv.x, uv.y, -distance) else {
                continue;
            };
            let foot = project_point_to_surface(&opening.surface, image.point).or_refuse(KernelStage::Refine, "project_point_to_surface")?;
            // Signed along the opening's OUTWARD normal: negative is the
            // material side, where the skin ends without reaching. A pole or
            // an apex has no readable normal; such a station is skipped.
            let Ok(outward) = face_normal(opening, foot.u, foot.v) else {
                continue;
            };
            let gap = -image.point.sub(foot.point).dot(outward);
            if gap > band && worst.is_none_or(|(_, seen)| gap > seen) {
                worst = Some((opening.id, gap));
            }
        }
    }
    Ok(worst)
}

/// Construction sheet for an inward skin that must cross a held curved
/// opening. The original trimmed face is still the material classifier; only
/// its construction sheet grows. Natural continuation preserves the carrier's
/// geometry, and the ordinary skin x opening imprint supplies the final trim.
/// A single open ruled patch is the scope measured by the Q1 suite. Closed
/// bands, holes and general free-form patches retain the existing refusal.
pub(super) fn curved_opening_reach_source(
    source: &BrepSolid,
    face: &FaceRecord,
    distance: f64,
) -> Result<Option<BrepSolid>, KernelRefusal> {
    if distance <= 0.0 || face.loops.len() != 1 || face.loops[0].coedges.len() != 4
        || (face.surface.degree_u != 1 && face.surface.degree_v != 1)
    {
        return Ok(None);
    }
    let (closed_u, closed_v) = face.surface.closed_directions()
        .or_refuse(KernelStage::Refine, "closed_directions")?;
    if closed_u || closed_v {
        return Ok(None);
    }
    let source_faces = source.shells.iter().flat_map(|shell| &shell.faces).collect::<Vec<_>>();
    for coedge in &face.loops[0].coedges {
        if let Some((mate, mate_use)) = junction_mate(&source_faces, face, coedge.edge_id) {
            // The rectangle replaces the use ordering. Smooth-boundary sync
            // needs the original uses and is a separate construction lane.
            if uses_are_tangent(face, coedge, mate, mate_use)? {
                return Ok(None);
            }
        }
    }
    let rectangle = full_rectangle_face(source, face)?;
    let rebuilt = source_by_id_lookup(
        &rectangle.shells.iter().flat_map(|shell| &shell.faces).collect::<Vec<_>>(),
        face.id,
    ).unwrap();
    let tolerance = 1e-7f64.max(crate::solid_scale(source) * 1e-9);
    let grown = match extended_ruled_wall(&rectangle, rebuilt, 2.0 * distance, tolerance)? {
        Ok(grown) => grown.solid,
        Err(reason) => {
            os_debug!("curved opening reach: source face {} declined: {reason}", face.id);
            return Ok(None);
        }
    };
    // Continuation is not permission to build an offset folded outside the
    // old trim. Run the ordinary certainty/carve gate on the entire new sheet.
    // A partial carve would require a new reach proof, so this lane declines it.
    if carve_folded_support(&grown, &grown.shells[0].faces[0], distance)?.is_some() {
        return Ok(None);
    }
    os_debug!("curved opening reach: source face {} uses its continued full rectangle", face.id);
    Ok(Some(grown))
}

pub(super) fn source_by_id_lookup<'a>(
    source_faces: &[&'a FaceRecord],
    face_id: u64,
) -> Option<&'a FaceRecord> {
    source_faces.iter().find(|face| face.id == face_id).copied()
}

pub(super) fn sample_separation(first: &[Vec3], second: &[Vec3]) -> f64 {
    first
        .iter()
        .flat_map(|a| second.iter().map(move |b| a.sub(*b).length()))
        .fold(f64::INFINITY, f64::min)
}

pub(super) fn opening_wall_seeds(
    opening: &FaceRecord,
    carrier: &FaceRecord,
    source: &BrepSolid,
    opening_set: &HashSet<u64>,
    distance: f64,
) -> Result<Vec<Vec2>, KernelRefusal> {
    let source_faces = source
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .collect::<Vec<_>>();
    let mut seeds = Vec::new();
    for opening_use in opening
        .loops
        .iter()
        .flat_map(|loop_record| &loop_record.coedges)
    {
        let Some((neighbor, neighbor_use)) = source_faces.iter().find_map(|face| {
            if face.id == opening.id || opening_set.contains(&face.id) {
                return None;
            }
            face.loops
                .iter()
                .flat_map(|loop_record| &loop_record.coedges)
                .find(|coedge| coedge.edge_id == opening_use.edge_id)
                .map(|coedge| (*face, coedge))
        }) else {
            continue;
        };
        let [opening_start, opening_end] = opening_use.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let opening_uv = opening_use
            .pcurve
            .evaluate((opening_start + opening_end) * 0.5).or_refuse(KernelStage::Refine, "evaluate")?;
        let original = opening.surface.evaluate(opening_uv.x, opening_uv.y).or_refuse(KernelStage::Refine, "evaluate")?;
        let [neighbor_start, neighbor_end] = neighbor_use.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let neighbor_uv = neighbor_use
            .pcurve
            .evaluate((neighbor_start + neighbor_end) * 0.5).or_refuse(KernelStage::Refine, "evaluate")?;
        // The opening point stepped off along the NEIGHBOUR's offset direction:
        // the shared evaluator's normal, but anchored at a point on a different
        // face, so only the direction is borrowed.
        let expected = original.add(
            face_offsets(neighbor)
                .normal(neighbor_uv.x, neighbor_uv.y).or_refuse(KernelStage::Refine, "normal")?
                .scale(-distance),
        );
        let halfway = original.add(expected.sub(original).scale(0.5));
        let projection = project_point_to_surface(&carrier.surface, halfway).or_refuse(KernelStage::Refine, "project_point_to_surface")?;
        seeds.push(Vec2 {
            x: projection.u,
            y: projection.v,
        });
    }
    Ok(seeds)
}

/// SHARP-SIDE lane: a curved retained face whose u-side meets a retained
/// neighbour at a SHARP junction, in an OUTWARD shell, has its offset carrier
/// built over its surface CONTINUED past that side, so the two offsets meet
/// at their mitre. Returns the source with that face so rebuilt, for the
/// carrier to be built over (the cut-rim lane's substitution), `Ok(None)`
/// where the lane does not apply, or `Err` naming why the continuation
/// cannot be built.
///
/// An outward shell's offsets meet at a SHARP convex corner past both source
/// rims: that is the L∞ convention `l-step-open-bottom` reads. A plane's
/// carrier grows there by sliding its net, but a curved carrier's
/// u-extension is a no-op (`offset_surface_constructed` grows only along
/// v rulings). A circle-segment D (a line closed by a circular arc) shelled
/// outward therefore refused with "connector edge left its plane" at every
/// distance (2026-09-26): the offset cylinder stopped at the arc's end ray,
/// short of the offset plane.
///
/// The continuation is `NurbsSurface::extend_natural`: the analytic
/// continuation of the terminal Bézier span in homogeneous coordinates. It is
/// EXACT on a conic, because a rational arc's continuation stays on its
/// circle, and on a plane or a ruling. On a polynomial free-form wall it is an
/// extrapolation, which the mitre is then defined on. Either way it is bounded:
/// each side grows by `1.5 ×` the extension the pipeline asked of it (headroom
/// so the crossing lands inside the trim, not on it). `extend_natural` refuses
/// a weight root, a fold or excessive growth, and the grown strip's offset
/// image must advance MONOTONICALLY across it (a regular offset, no cusp).
/// Each is a refusal by name, not the connector's symptom. Nothing inside
/// the original domain moves, so every `(u, v)` still names the same point.
///
/// Qualification, narrow: an outward shell; a curved (non-affine) face, not
/// u-closed; one loop of exactly four uses, one along each domain isoline (a
/// full-rectangle trim, every extruded wall's); and a u-side the pipeline
/// asked to grow whose mate is RETAINED and meets it at a sharp junction. The
/// loop is edited IN PLACE: use `i` stays the same side, so
/// `carrier_use_imaging`'s equal-count shortcut still images a tangent
/// v-side neighbour correctly.
pub(super) fn sharp_side_continued_source(
    source: &BrepSolid,
    face: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    distance: f64,
    extension: &crate::CarrierExtension,
) -> Result<Option<BrepSolid>, KernelRefusal> {
    use crate::SurfaceSide;
    let profile_reach = distance > 0.0
        && brep_geometry::env_read::var("BREP_OFFSET_PROFILE_REACH").as_deref() != Ok("0");
    if (distance >= 0.0 && !profile_reach) || face.loops.len() != 1 || face.loops[0].coedges.len() != 4 {
        return Ok(None);
    }
    if !profile_reach && extension.u_min <= 0.0 && extension.u_max <= 0.0 {
        return Ok(None);
    }
    let surface = &face.surface;
    if surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        return Ok(None);
    }
    if profile_reach {
        // This lane continues a planar drafted support in a nonlinear chart.
        // Curved or singular revolve caps retain their established reach road.
        // Positive weights and a coplanar control hull certify the whole sheet,
        // rather than inferring planarity from the station samples alone.
        let plane_band = (crate::solid_scale(source).max(1.0) * 1e-9).max(1e-9);
        let Ok(Some((origin, normal))) = planar_surface_frame(surface, plane_band) else {
            return Ok(None);
        };
        for control in surface.control_points.iter().flatten() {
            let Ok(point) = control.point() else { return Ok(None); };
            if control.w <= 0.0 || point.sub(origin).dot(normal).abs() > plane_band {
                return Ok(None);
            }
        }
    }
    let (closed_u, _) = surface.closed_directions().or_refuse(KernelStage::Refine, "closed_directions")?;
    if closed_u {
        return Ok(None);
    }
    let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let band_u = 1e-9 * (u1 - u0).abs().max(1.0);
    let band_v = 1e-9 * (v1 - v0).abs().max(1.0);
    // Which domain side each use runs along: 0 u0, 1 u1, 2 v0, 3 v1.
    let mut sides = [usize::MAX; 4];
    for (index, coedge) in face.loops[0].coedges.iter().enumerate() {
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let mut on = [true; 4];
        for sample in 0..=8 {
            let uv = coedge.pcurve.evaluate(q0 + (q1 - q0) * sample as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
            on[0] &= (uv.x - u0).abs() <= band_u;
            on[1] &= (uv.x - u1).abs() <= band_u;
            on[2] &= (uv.y - v0).abs() <= band_v;
            on[3] &= (uv.y - v1).abs() <= band_v;
        }
        let Some(side) = on.iter().position(|hit| *hit) else {
            return Ok(None);
        };
        sides[index] = side;
    }
    let mut seen = sides;
    seen.sort_unstable();
    if seen != [0, 1, 2, 3] {
        return Ok(None);
    }
    // The u-sides to continue: asked to grow, mate retained, junction sharp.
    let mut grow = [0.0f64; 2];
    let mut opening_planes: [Option<(Vec3, Vec3)>; 2] = [None, None];
    for (index, coedge) in face.loops[0].coedges.iter().enumerate() {
        let side = sides[index];
        if side > 1 {
            continue;
        }
        let asked = if side == 0 { extension.u_min } else { extension.u_max };
        if !profile_reach && asked <= 0.0 {
            continue;
        }
        let Some((mate, mate_use)) = junction_mate(source_faces, face, coedge.edge_id) else {
            continue;
        };
        if profile_reach {
            // A drafted/profile end in U is not the linear-V reach lane's
            // case. Continue its own terminal span, preserving all four uses
            // so tangent-neighbour synchronization still has the same image.
            if !opening_set.contains(&mate.id) { continue; }
            let band = 2e-3f64.max(crate::solid_scale(source) * 5e-5);
            let Some((point, _)) = planar_surface_frame(&mate.surface, band)? else { continue; };
            let [ou0,ou1] = mate.surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
            let [ov0,ov1] = mate.surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
            let normal = face_normal(mate, (ou0+ou1)*0.5, (ov0+ov1)*0.5)?;
            let offsets = face_offsets(face);
            let mut worst_gap = f64::NEG_INFINITY;
            let u = if side == 0 { u0 } else { u1 };
            for station in 0..=8 {
                let v = v0 + (v1-v0)*station as f64/8.0;
                let Ok(image) = offsets.at(u, v, -distance) else {
                    return Ok(None);
                };
                worst_gap = worst_gap.max(-image.point.sub(point).dot(normal));
            }
            // Only a measured short skin takes this new road. Coincident
            // rims and skins already crossing keep their existing path.
            if worst_gap <= band { continue; }
            opening_planes[side] = Some((point, normal));
            grow[side] = 2.0 * distance;
            continue;
        }
        if opening_set.contains(&mate.id) || uses_are_tangent(face, coedge, mate, mate_use)? {
            continue;
        }
        grow[side] = asked * 1.5;
    }
    if grow == [0.0, 0.0] {
        return Ok(None);
    }
    const STATIONS: usize = 8;
    let mut grown = surface.clone();
    let mut reach = [u0, u1];
    for (slot, side) in [SurfaceSide::UMin, SurfaceSide::UMax].into_iter().enumerate() {
        let wanted = grow[slot];
        if wanted <= 0.0 {
            continue;
        }
        let u_end = if slot == 0 { u0 } else { u1 };
        let sense = if slot == 0 { -1.0 } else { 1.0 };
        let mut speed = f64::INFINITY;
        for index in 0..=STATIONS {
            let v = v0 + (v1 - v0) * index as f64 / STATIONS as f64;
            speed = speed.min(surface.derivatives(u_end, v, 1).or_refuse(KernelStage::Refine, "derivatives")?[1][0].length());
        }
        if !(speed > 0.0) {
            return Err(KernelRefusal::unsupported(KernelStage::Refine, refusals::SHARP_SIDE_CONTINUATION, format!(
                "offset_shell: source face {}'s offset carrier cannot be built past its sharp {side:?} \
                 side: the side has no speed to continue along",
                face.id
            )));
        }
        let mut delta = wanted / speed;
        let mut accepted = None;
        for _ in 0..8 {
            let candidate = grown.extend_natural(side, delta).map_err(|refusal| {
                KernelRefusal::unsupported(
                    KernelStage::Refine,
                    refusals::SHARP_SIDE_CONTINUATION,
                    format!(
                        "offset_shell: source face {}'s offset carrier cannot be built past its sharp \
                         {side:?} side by {wanted:.6}: {refusal}",
                        face.id
                    ),
                )
            })?;
            // The OFFSET image's travel across the strip, the least over the
            // stations, and that it advances monotonically at each.
            let offsets = crate::OffsetEvaluator::new(
                "offset_shell",
                &candidate,
                crate::OffsetNormal::Face { same_sense: face.same_sense },
            );
            let mut least = f64::INFINITY;
            let mut opening_clearance = f64::INFINITY;
            for index in 0..=STATIONS {
                let v = v0 + (v1 - v0) * index as f64 / STATIONS as f64;
                let start = offsets.at(u_end, v, -distance).or_refuse(KernelStage::Refine, "at")?.point;
                let far = offsets.at(u_end + sense * delta, v, -distance).or_refuse(KernelStage::Refine, "at")?.point;
                if let Some((point, normal)) = opening_planes[slot] {
                    opening_clearance = opening_clearance.min(far.sub(point).dot(normal));
                }
                let direction = far.sub(start);
                let mut previous = start;
                for step in 1..=16 {
                    let point = offsets.at(u_end + sense * delta * step as f64 / 16.0, v, -distance).or_refuse(KernelStage::Refine, "at")?.point;
                    if point.sub(previous).dot(direction) <= 0.0 {
                        return Err(KernelRefusal::unsupported(KernelStage::Refine, refusals::SHARP_SIDE_CONTINUATION, format!(
                            "offset_shell: source face {}'s offset carrier cannot be built past its \
                             sharp {side:?} side: the continued surface's offset turns back \
                             {:.3} of the way across the strip (a cusp of the offset)",
                            face.id,
                            step as f64 / 16.0
                        )));
                    }
                    previous = point;
                }
                least = least.min(direction.length());
            }
            let clears_opening = opening_clearance >= 0.25 * distance.abs();
            if least >= wanted * (1.0 - 1e-9) && clears_opening {
                accepted = Some(candidate);
                break;
            }
            if !clears_opening {
                delta *= 2.0;
            } else {
                delta *= (wanted / least.max(wanted * 1e-3)) * 1.05;
            }
        }
        let Some(candidate) = accepted else {
            return Err(KernelRefusal::unsupported(KernelStage::Refine, refusals::SHARP_SIDE_CONTINUATION, format!(
                "offset_shell: source face {}'s offset carrier cannot be built past its sharp {side:?} \
                 side: its offset does not travel {wanted:.6} within eight refinements",
                face.id
            )));
        };
        grown = candidate;
        reach[slot] = u_end + sense * delta;
    }
    // The loop, edited in place: the same four uses in the same order and
    // sense, each now running along its side of the continued rectangle.
    let mut solid = source.clone();
    let mut next_id = solid
        .vertices
        .iter()
        .map(|vertex| vertex.id)
        .chain(solid.edges.iter().map(|edge| edge.id))
        .chain(solid.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| {
            face.loops
                .iter()
                .flat_map(|loop_record| loop_record.coedges.iter().map(|coedge| coedge.id).chain([loop_record.id]))
        }))
        .max()
        .unwrap_or(0)
        + 1;
    let [ua, ub] = reach;
    let corners = [(ua, v0), (ub, v0), (ub, v1), (ua, v1)];
    let mut corner_ids = [0u64; 4];
    for (slot, (u, v)) in corners.into_iter().enumerate() {
        solid.vertices.push(VertexRecord { id: next_id, point: grown.evaluate(u, v).or_refuse(KernelStage::Refine, "evaluate")? });
        corner_ids[slot] = next_id;
        next_id += 1;
    }
    // Each side's isoline in increasing parameter, with its corner vertices.
    let side_edge = |side: usize| -> Result<(crate::NurbsCurve, u64, u64, Vec3, Vec3), KernelRefusal> {
        let flat = |u: f64, v: f64| Vec3::new(u, v, 0.0);
        Ok(match side {
            0 => (grown.iso_curve_u(ua).or_refuse(KernelStage::Refine, "iso_curve_u")?, corner_ids[0], corner_ids[3], flat(ua, v0), flat(ua, v1)),
            1 => (grown.iso_curve_u(ub).or_refuse(KernelStage::Refine, "iso_curve_u")?, corner_ids[1], corner_ids[2], flat(ub, v0), flat(ub, v1)),
            2 => (grown.iso_curve_v(v0).or_refuse(KernelStage::Refine, "iso_curve_v")?, corner_ids[0], corner_ids[1], flat(ua, v0), flat(ub, v0)),
            _ => (grown.iso_curve_v(v1).or_refuse(KernelStage::Refine, "iso_curve_v")?, corner_ids[3], corner_ids[2], flat(ua, v1), flat(ub, v1)),
        })
    };
    let mut rebuilt = face.clone();
    rebuilt.surface = grown.clone();
    for (index, coedge) in rebuilt.loops[0].coedges.iter_mut().enumerate() {
        let (curve, start, end, from, to) = side_edge(sides[index])?;
        // The old use's own sense along its isoline.
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let (a, b) = (coedge.pcurve.evaluate(q0).or_refuse(KernelStage::Refine, "evaluate")?, coedge.pcurve.evaluate(q1).or_refuse(KernelStage::Refine, "evaluate")?);
        let increasing = if sides[index] <= 1 { b.y > a.y } else { b.x > a.x };
        let [t0, t1] = curve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let edge_id = next_id;
        next_id += 1;
        solid.edges.push(EdgeRecord {
            id: edge_id,
            curve,
            t0,
            t1,
            start_vertex_id: start,
            end_vertex_id: end,
            degenerate: false,
            name: None,
        });
        coedge.edge_id = edge_id;
        coedge.forward = increasing;
        coedge.pcurve = if increasing { crate::make_line(from, to).or_refuse(KernelStage::Refine, "make_line")? } else { crate::make_line(to, from).or_refuse(KernelStage::Refine, "make_line")? };
    }
    for shell in &mut solid.shells {
        for existing in &mut shell.faces {
            if existing.id == face.id {
                *existing = rebuilt.clone();
            }
        }
    }
    os_debug!(
        "sharp-side lane: source face {} continued to u = [{ua:.6}, {ub:.6}] from [{u0:.6}, {u1:.6}] for its \
         sharp outward corner(s)",
        face.id
    );
    Ok(Some(solid))
}

/// APEX REACH of an inward reflex-extended carrier, per trim side
/// `[u_min, u_max, v_min, v_max]` (zero where nothing is asked).
///
/// A reflex edge whose end is the APEX of a corner blend (a retained face
/// with a degenerate edge there: the ball rolled around a reflex vertical
/// edge under a filleted top) has its mitre end ON that blend's offset, well
/// past the rim the face shares with its tangent neighbour at the apex: the
/// offset corner is a ring torus whose hole is the apex's |d| circle, so the
/// mitre line rises sqrt((R−d)² − (R−ρ)²) above the rim (0.48 for R 1.2,
/// d 0.1 in the 2026-10-18 report). The uniform reflex extension (0.26
/// there) stops short of it, and a carrier whose grown edge ends INSIDE the
/// corner's offset leaves that edge one-use. So the side running smoothly
/// through the apex grows past the whole corner face: its farthest vertex
/// from the apex plus |d|.
pub(super) fn apex_corner_reach(
    source: &BrepSolid,
    face: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    distance: f64,
) -> Result<[f64; 4], KernelRefusal> {
    let mut reach = [0.0f64; 4];
    if distance <= 0.0 {
        return Ok(reach);
    }
    let edge_by_id = source.edges.iter().map(|edge| (edge.id, edge)).collect::<HashMap<_, _>>();
    let point_of = |id: u64| source.vertices.iter().find(|vertex| vertex.id == id).map(|vertex| vertex.point);
    // Apex vertex → the corner face's reach past it.
    let mut apex_reach = HashMap::<u64, f64>::default();
    for other in source_faces {
        if other.id == face.id || opening_set.contains(&other.id) {
            continue;
        }
        for coedge in other.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
                continue;
            };
            if !edge.degenerate {
                continue;
            }
            let Some(apex) = point_of(edge.start_vertex_id) else {
                continue;
            };
            let mut farthest = 0.0f64;
            for use_record in other.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
                if let Some(other_edge) = edge_by_id.get(&use_record.edge_id) {
                    for id in [other_edge.start_vertex_id, other_edge.end_vertex_id] {
                        if let Some(point) = point_of(id) {
                            farthest = farthest.max(point.sub(apex).length());
                        }
                    }
                }
            }
            let entry = apex_reach.entry(edge.start_vertex_id).or_insert(0.0);
            *entry = entry.max(farthest + distance);
        }
    }
    if apex_reach.is_empty() {
        return Ok(reach);
    }
    // The trim's uv box, and which side a use runs along.
    let mut low = Vec2 { x: f64::INFINITY, y: f64::INFINITY };
    let mut high = Vec2 { x: f64::NEG_INFINITY, y: f64::NEG_INFINITY };
    for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        for sample in 0..=8 {
            let uv = coedge.pcurve.evaluate(q0 + (q1 - q0) * sample as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
            low.x = low.x.min(uv.x);
            low.y = low.y.min(uv.y);
            high.x = high.x.max(uv.x);
            high.y = high.y.max(uv.y);
        }
    }
    let band_u = 1e-9 * (high.x - low.x).abs().max(1.0);
    let band_v = 1e-9 * (high.y - low.y).abs().max(1.0);
    for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
        let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        let wanted = [edge.start_vertex_id, edge.end_vertex_id]
            .iter()
            .filter_map(|id| apex_reach.get(id))
            .fold(0.0f64, |worst, reach| worst.max(*reach));
        if wanted <= 0.0 {
            continue;
        }
        let Some((mate, mate_use)) = junction_mate(source_faces, face, coedge.edge_id) else {
            continue;
        };
        if opening_set.contains(&mate.id) || !uses_are_tangent(face, coedge, mate, mate_use)? {
            continue;
        }
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let mut on = [true; 4];
        for sample in 0..=8 {
            let uv = coedge.pcurve.evaluate(q0 + (q1 - q0) * sample as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
            on[0] &= (uv.x - low.x).abs() <= band_u;
            on[1] &= (uv.x - high.x).abs() <= band_u;
            on[2] &= (uv.y - low.y).abs() <= band_v;
            on[3] &= (uv.y - high.y).abs() <= band_v;
        }
        if let Some(side) = on.iter().position(|hit| *hit) {
            reach[side] = reach[side].max(wanted);
        }
    }
    Ok(reach)
}

/// `BREP_OFFSET_REFLEX_SIDE_DOMAIN_END` (default on; `=0` restores the
/// decline): a reflex side whose asked reach (the carrier padding, 1.5 times
/// the distance) would carry it past its surface's domain stops at the
/// domain's end when the offset there still runs past the mitre with its
/// neighbour (`REFLEX_SIDE_MITRE_MARGIN` times the distance times the widest
/// station's `miter_tan`).
///
/// Cause (a reported stepped bar ending in a revolved disc, shelled through
/// its start cap): the disc's concave rim fillet meets the bar's side plane
/// at a reflex junction. Up to a wall of 0.745 the padded reach fit inside the
/// fillet surface's domain; past it the side declined, the fillet's offset
/// kept its source-sized trim, the side plane's offset no longer cut it, and
/// the shell refused as a sealed hollow that does not exist.
pub(super) fn reflex_side_domain_end_on() -> bool {
    switch!("BREP_OFFSET_REFLEX_SIDE_DOMAIN_END", true)
}

/// The mitre reach a side stopped at its domain's end must clear, as a
/// multiple of the exact mitre overshoot: a chord across a curved strip
/// overstates how far the strip runs across the neighbour's offset.
const REFLEX_SIDE_MITRE_MARGIN: f64 = 1.25;

/// REFLEX-SIDE lane: a curved retained face whose trim is a uv RECTANGLE
/// strictly inside its surface's domain, with a u-side meeting a retained
/// neighbour at a REFLEX junction, in an INWARD shell, has its offset carrier
/// built over the same surface with that u-side moved outward in u, so the
/// two offsets meet at their mitre. Returns the source with that face so
/// rebuilt (the sharp-side lane's substitution), or `Ok(None)` where the lane
/// does not apply.
///
/// An inward offset of a reflex junction meets its neighbour's offset past
/// both source rims, which is why `reflex_extension` grows the carriers. A
/// plane grows by sliding its net and a ruled carrier along its rulings, but
/// a curved carrier's u-extension is a no-op. A cylinder unioned into a box
/// side (the 2026-10-18 report: a 10 box, an r 2.03 cylinder across its +x
/// face, the top filleted, shelled 0.1 through the bottom) keeps only the
/// arcs outside the box, each ending on the box face at a reflex vertical
/// edge: the offset cylinder stopped at that edge's ray, short of the offset
/// plane, the plane × cylinder pair found no section, and the assembly left
/// 30 one-use rims (non-integral genus).
///
/// The surface there is the whole cylinder, so nothing has to be
/// extrapolated: the trim's side moves inside the domain and every `(u, v)`
/// still names the same point. A side the move would carry past the domain
/// (or across a closed surface's seam) declines. The four uses keep their
/// order and sense, so `carrier_use_imaging`'s equal-count shortcut still
/// images a tangent v-side neighbour.
pub(super) fn reflex_side_widened_source(
    source: &BrepSolid,
    face: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    distance: f64,
    extension: &crate::CarrierExtension,
) -> Result<Option<BrepSolid>, KernelRefusal> {
    if distance <= 0.0 || face.loops.len() != 1 || face.loops[0].coedges.len() != 4 {
        return Ok(None);
    }
    if extension.u_min <= 0.0 && extension.u_max <= 0.0 {
        return Ok(None);
    }
    let surface = &face.surface;
    if surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        return Ok(None);
    }
    let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let band_u = 1e-9 * (u1 - u0).abs().max(1.0);
    let band_v = 1e-9 * (v1 - v0).abs().max(1.0);
    // Each use's isoline: (true, u) for a constant-u use, (false, v) for a
    // constant-v one; anything else is not a rectangle.
    let mut isolines = Vec::with_capacity(4);
    for coedge in &face.loops[0].coedges {
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let first = coedge.pcurve.evaluate(q0).or_refuse(KernelStage::Refine, "evaluate")?;
        let (mut on_u, mut on_v) = (true, true);
        for sample in 1..=8 {
            let uv = coedge.pcurve.evaluate(q0 + (q1 - q0) * sample as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
            on_u &= (uv.x - first.x).abs() <= band_u;
            on_v &= (uv.y - first.y).abs() <= band_v;
        }
        isolines.push(match (on_u, on_v) {
            (true, false) => (true, first.x),
            (false, true) => (false, first.y),
            _ => return Ok(None),
        });
    }
    let u_sides = isolines.iter().filter(|(along_u, _)| *along_u).map(|(_, at)| *at).collect::<Vec<_>>();
    let v_sides = isolines.iter().filter(|(along_u, _)| !*along_u).map(|(_, at)| *at).collect::<Vec<_>>();
    if u_sides.len() != 2 || v_sides.len() != 2 {
        return Ok(None);
    }
    let (ua, ub) = (u_sides[0].min(u_sides[1]), u_sides[0].max(u_sides[1]));
    let (va, vb) = (v_sides[0].min(v_sides[1]), v_sides[0].max(v_sides[1]));
    if ub - ua <= band_u || vb - va <= band_v {
        return Ok(None);
    }
    let edge_by_id = source.edges.iter().map(|edge| (edge.id, edge)).collect::<HashMap<_, _>>();
    // The u-sides to widen: asked to grow, mate retained, every sharp
    // station of the junction reflex.
    let mut grow = [0.0f64; 2];
    // Per side, the widest mitre overshoot per unit distance over its reflex
    // stations: how far past its rim the offset must run to meet the
    // neighbour's offset.
    let mut overshoot = [0.0f64; 2];
    for (coedge, (along_u, at)) in face.loops[0].coedges.iter().zip(&isolines) {
        if !*along_u {
            continue;
        }
        let slot = if (*at - ua).abs() <= band_u { 0 } else { 1 };
        let asked = if slot == 0 { extension.u_min } else { extension.u_max };
        if asked <= 0.0 {
            continue;
        }
        let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        let Some((mate, mate_use)) = junction_mate(source_faces, face, coedge.edge_id) else {
            continue;
        };
        if opening_set.contains(&mate.id) || uses_are_tangent(face, coedge, mate, mate_use)? {
            continue;
        }
        let stations = junction_stations(face, coedge, edge, mate)?;
        if stations.is_empty() || stations.iter().any(|station| station.is_convex()) {
            continue;
        }
        grow[slot] = asked;
        overshoot[slot] = stations.iter().map(JunctionStation::miter_tan).fold(overshoot[slot], f64::max);
    }
    if grow == [0.0, 0.0] {
        return Ok(None);
    }
    const STATIONS: usize = 8;
    let offsets = crate::OffsetEvaluator::new(
        "offset_shell",
        surface,
        crate::OffsetNormal::Face { same_sense: face.same_sense },
    );
    let mut reach = [ua, ub];
    for slot in 0..2 {
        let wanted = grow[slot];
        if wanted <= 0.0 {
            continue;
        }
        let u_end = reach[slot];
        let sense = if slot == 0 { -1.0 } else { 1.0 };
        let mut speed = f64::INFINITY;
        for index in 0..=STATIONS {
            let v = va + (vb - va) * index as f64 / STATIONS as f64;
            speed = speed.min(surface.derivatives(u_end, v, 1).or_refuse(KernelStage::Refine, "derivatives")?[1][0].length());
        }
        if !(speed > 0.0) {
            return Ok(None);
        }
        // The OFFSET image must travel `wanted` across the strip, the least
        // over the stations, advancing monotonically at each (a regular
        // offset, no cusp); the strip must stay inside the domain.
        let mut delta = wanted / speed;
        let mut accepted = None;
        // Where the asked reach would leave the domain, the side may stop at
        // the domain's end if the offset still runs past the mitre there:
        // the asked reach is a padding of the distance, the mitre is what the
        // neighbour's offset needs to cut this one.
        let needed = (distance * overshoot[slot] * REFLEX_SIDE_MITRE_MARGIN).min(wanted);
        for _ in 0..8 {
            let mut far_u = u_end + sense * delta;
            let past = far_u < u0 + band_u || far_u > u1 - band_u;
            if past {
                if !reflex_side_domain_end_on() || !(needed > 0.0) {
                    return Ok(None);
                }
                far_u = if slot == 0 { u0 + 2.0 * band_u } else { u1 - 2.0 * band_u };
                if sense * (far_u - u_end) <= 0.0 {
                    return Ok(None);
                }
                delta = sense * (far_u - u_end);
            }
            let mut least = f64::INFINITY;
            for index in 0..=STATIONS {
                let v = va + (vb - va) * index as f64 / STATIONS as f64;
                let start = offsets.at(u_end, v, -distance).or_refuse(KernelStage::Refine, "at")?.point;
                let far = offsets.at(far_u, v, -distance).or_refuse(KernelStage::Refine, "at")?.point;
                let direction = far.sub(start);
                let mut previous = start;
                for step in 1..=16 {
                    let point = offsets.at(u_end + sense * delta * step as f64 / 16.0, v, -distance).or_refuse(KernelStage::Refine, "at")?.point;
                    if point.sub(previous).dot(direction) <= 0.0 {
                        return Ok(None);
                    }
                    previous = point;
                }
                least = least.min(direction.length());
            }
            if least >= wanted * (1.0 - 1e-9) {
                accepted = Some(far_u);
                break;
            }
            if past {
                if least >= needed {
                    os_debug!(
                        "reflex-side lane: face {} side {slot} stops at its domain's end, {least:.6} past its rim (asked {wanted:.6}, the mitre needs {needed:.6})",
                        face.id
                    );
                    accepted = Some(far_u);
                }
                break;
            }
            delta *= (wanted / least.max(wanted * 1e-3)) * 1.05;
        }
        let Some(far_u) = accepted else {
            return Ok(None);
        };
        reach[slot] = far_u;
    }
    let ua_source = ua;
    let [ua, ub] = reach;
    let mut solid = source.clone();
    let mut next_id = solid
        .vertices
        .iter()
        .map(|vertex| vertex.id)
        .chain(solid.edges.iter().map(|edge| edge.id))
        .chain(solid.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| {
            face.loops
                .iter()
                .flat_map(|loop_record| loop_record.coedges.iter().map(|coedge| coedge.id).chain([loop_record.id]))
        }))
        .max()
        .unwrap_or(0)
        + 1;
    let corners = [(ua, va), (ub, va), (ub, vb), (ua, vb)];
    let mut corner_ids = [0u64; 4];
    for (slot, (u, v)) in corners.into_iter().enumerate() {
        solid.vertices.push(VertexRecord { id: next_id, point: surface.evaluate(u, v).or_refuse(KernelStage::Refine, "evaluate")? });
        corner_ids[slot] = next_id;
        next_id += 1;
    }
    let mut rebuilt = face.clone();
    for (coedge, (along_u, at)) in rebuilt.loops[0].coedges.iter_mut().zip(&isolines) {
        let flat = |u: f64, v: f64| Vec3::new(u, v, 0.0);
        // Each side's isoline in increasing parameter, with its corners and
        // its parameter range on that isoline.
        let (curve, start, end, from, to, t0, t1) = if *along_u {
            let low = (*at - ua_source).abs() <= band_u;
            let u = if low { ua } else { ub };
            let (start, end) = if low { (corner_ids[0], corner_ids[3]) } else { (corner_ids[1], corner_ids[2]) };
            (surface.iso_curve_u(u).or_refuse(KernelStage::Refine, "iso_curve_u")?, start, end, flat(u, va), flat(u, vb), va, vb)
        } else {
            let low = (*at - va).abs() <= band_v;
            let v = if low { va } else { vb };
            let (start, end) = if low { (corner_ids[0], corner_ids[1]) } else { (corner_ids[3], corner_ids[2]) };
            (surface.iso_curve_v(v).or_refuse(KernelStage::Refine, "iso_curve_v")?, start, end, flat(ua, v), flat(ub, v), ua, ub)
        };
        // The old use's own sense along its isoline.
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let (a, b) = (coedge.pcurve.evaluate(q0).or_refuse(KernelStage::Refine, "evaluate")?, coedge.pcurve.evaluate(q1).or_refuse(KernelStage::Refine, "evaluate")?);
        let increasing = if *along_u { b.y > a.y } else { b.x > a.x };
        let edge_id = next_id;
        next_id += 1;
        solid.edges.push(EdgeRecord {
            id: edge_id,
            curve,
            t0,
            t1,
            start_vertex_id: start,
            end_vertex_id: end,
            degenerate: false,
            name: None,
        });
        coedge.edge_id = edge_id;
        coedge.forward = increasing;
        coedge.pcurve = if increasing { crate::make_line(from, to).or_refuse(KernelStage::Refine, "make_line")? } else { crate::make_line(to, from).or_refuse(KernelStage::Refine, "make_line")? };
    }
    for shell in &mut solid.shells {
        for existing in &mut shell.faces {
            if existing.id == face.id {
                *existing = rebuilt.clone();
            }
        }
    }
    os_debug!(
        "reflex-side lane: source face {} widened to u = [{ua:.6}, {ub:.6}] for its reflex inward junction(s)",
        face.id
    );
    Ok(Some(solid))
}


/// `BREP_OFFSET_BAND_REACH` (default on; `=0` restores): the band-reach lane below.
pub(super) fn band_reach_enabled() -> bool {
    switch!("BREP_OFFSET_BAND_REACH", true)
}


/// BAND-REACH lane: a curved retained face trimmed to a BAND of a u-closed
/// surface (two uses of one seam edge along `u0`/`u1`, two full-period
/// isolines `v = va`, `v = vb`), in an OUTWARD offset, whose v-sides the
/// pipeline asked to grow, has its offset carrier built over the band WIDENED
/// along v toward the surface's ends, so its offset meets the offsets of its
/// sharp neighbours. Returns the source with that face so rebuilt (the
/// sharp-side lane's substitution), or `Ok(None)` where the lane does not
/// apply.
///
/// Cause (napkin ring grown by 1, 2026-11-06): the ball's band offsets to the
/// concentric sphere of radius 6, a closed-form carrier that clones the band's
/// trim. `offset_surface_constructed` cannot grow it (the sphere lane takes no
/// extension, "the extension cannot reach a sphere"), so the carrier stops at
/// the image of the rim, r = 3.6 at z = ±4.8, while the bore's offset (r = 2)
/// crosses the sphere at z = ±5.657: "one-call imprint: 2 members, 1 admitted
/// pairs, 0 pieces", and every rim of both carriers stayed one-use ("unwelded
/// rim ... curved-solid opening is not yet supported").
///
/// The widening is along the surface itself, so every `(u, v)` still names
/// the same point and the offset of the widened band is the same carrier
/// with a larger trim. Each side grows by the arc length the pipeline asked
/// (read on the source along four meridians, the farthest taken), clamped to
/// stop 2% of the v domain short of the surface's end, so a pole is never
/// reached. The surplus past the true section is cut by the neighbour's
/// imprint and dropped by the ordinary selection. The loop is edited IN
/// PLACE: the same four uses in the same order, each on its side. A v-linear
/// band (a cylinder, a cone) is left to the ruled extension.
pub(super) fn band_reach_continued_source(
    source: &BrepSolid,
    face: &FaceRecord,
    distance: f64,
    extension: &crate::CarrierExtension,
) -> Result<Option<BrepSolid>, KernelRefusal> {
    if !band_reach_enabled() || distance >= 0.0 || face.loops.len() != 1 || face.loops[0].coedges.len() != 4 {
        return Ok(None);
    }
    if extension.v_min <= 0.0 && extension.v_max <= 0.0 {
        return Ok(None);
    }
    let surface = &face.surface;
    // A v-linear net (a cylinder, a cone) is grown along its rulings by
    // `offset_surface_constructed` already; only a curved meridian is not.
    if surface.degree_v < 2 || surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        return Ok(None);
    }
    let (closed_u, closed_v) = surface.closed_directions().or_refuse(KernelStage::Refine, "closed_directions")?;
    if !closed_u || closed_v {
        return Ok(None);
    }
    let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let band_u = 1e-9 * (u1 - u0).abs().max(1.0);
    let band_v = 1e-9 * (v1 - v0).abs().max(1.0);
    // Per use: Some(true) a seam use (constant u at a domain end), Some(false)
    // a full-period isoline (constant v strictly inside the domain); with the
    // use's constant coordinate and whether it runs in increasing parameter.
    let mut kinds = Vec::with_capacity(4);
    for coedge in &face.loops[0].coedges {
        let [q0, q1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        let samples = (0..=8)
            .map(|index| coedge.pcurve.evaluate(q0 + (q1 - q0) * index as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate"))
            .collect::<Result<Vec<_>, KernelRefusal>>()?;
        let (first, last) = (samples[0], samples[8]);
        let const_u = samples.iter().all(|uv| (uv.x - first.x).abs() <= band_u);
        let const_v = samples.iter().all(|uv| (uv.y - first.y).abs() <= band_v);
        if const_u && ((first.x - u0).abs() <= band_u || (first.x - u1).abs() <= band_u) && !const_v {
            kinds.push((true, first.x, last.y > first.y));
        } else if const_v
            && first.y > v0 + band_v
            && first.y < v1 - band_v
            && ((last.x - first.x).abs() - (u1 - u0)).abs() <= 1e-6 * (u1 - u0).abs().max(1.0)
        {
            kinds.push((false, first.y, last.x > first.x));
        } else {
            return Ok(None);
        }
    }
    let seams = kinds.iter().enumerate().filter(|(_, kind)| kind.0).map(|(index, _)| index).collect::<Vec<_>>();
    let rings = kinds.iter().enumerate().filter(|(_, kind)| !kind.0).map(|(index, _)| index).collect::<Vec<_>>();
    if seams.len() != 2 || rings.len() != 2 {
        return Ok(None);
    }
    let coedges = &face.loops[0].coedges;
    if coedges[seams[0]].edge_id != coedges[seams[1]].edge_id {
        return Ok(None);
    }
    let (va, vb) = {
        let (a, b) = (kinds[rings[0]].1, kinds[rings[1]].1);
        if (a - b).abs() <= band_v {
            return Ok(None);
        }
        (a.min(b), a.max(b))
    };
    // The v reached by travelling `length` from `start` (sense ±1) along four
    // meridians, the farthest of them, never past `limit`.
    let reach = |start: f64, sense: f64, length: f64, limit: f64| -> Result<f64, KernelRefusal> {
        if length <= 0.0 {
            return Ok(start);
        }
        const STEPS: usize = 2048;
        let step = (v1 - v0) / STEPS as f64;
        let mut farthest = start;
        for station in 0..4 {
            let u = u0 + (u1 - u0) * (station as f64 + 0.5) / 4.0;
            let mut v = start;
            let mut previous = surface.evaluate(u, v).or_refuse(KernelStage::Refine, "evaluate")?;
            let mut travelled = 0.0;
            while travelled < length {
                let next = v + sense * step;
                if (next - limit) * sense >= 0.0 {
                    v = limit;
                    break;
                }
                let point = surface.evaluate(u, next).or_refuse(KernelStage::Refine, "evaluate")?;
                travelled += point.sub(previous).length();
                previous = point;
                v = next;
            }
            if (v - farthest) * sense > 0.0 {
                farthest = v;
            }
        }
        Ok(farthest)
    };
    let margin = 0.02 * (v1 - v0);
    let new_va = reach(va, -1.0, extension.v_min, v0 + margin)?.min(va);
    let new_vb = reach(vb, 1.0, extension.v_max, v1 - margin)?.max(vb);
    if new_va >= va - band_v && new_vb <= vb + band_v {
        return Ok(None);
    }
    let mut solid = source.clone();
    let mut next_id = solid
        .vertices
        .iter()
        .map(|vertex| vertex.id)
        .chain(solid.edges.iter().map(|edge| edge.id))
        .chain(solid.shells.iter().flat_map(|shell| &shell.faces).flat_map(|face| {
            face.loops
                .iter()
                .flat_map(|loop_record| loop_record.coedges.iter().map(|coedge| coedge.id).chain([loop_record.id]))
        }))
        .max()
        .unwrap_or(0)
        + 1;
    let low_vertex = next_id;
    let high_vertex = next_id + 1;
    next_id += 2;
    solid.vertices.push(VertexRecord { id: low_vertex, point: surface.evaluate(u0, new_va).or_refuse(KernelStage::Refine, "evaluate")? });
    solid.vertices.push(VertexRecord { id: high_vertex, point: surface.evaluate(u0, new_vb).or_refuse(KernelStage::Refine, "evaluate")? });
    let ring_edge = |v: f64, vertex: u64, id: u64| -> Result<EdgeRecord, KernelRefusal> {
        let curve = surface.iso_curve_v(v).or_refuse(KernelStage::Refine, "iso_curve_v")?;
        let [t0, t1] = curve.domain().or_refuse(KernelStage::Refine, "domain")?;
        Ok(EdgeRecord { id, curve, t0, t1, start_vertex_id: vertex, end_vertex_id: vertex, degenerate: false, name: None })
    };
    let (low_edge, high_edge, seam_edge) = (next_id, next_id + 1, next_id + 2);
    next_id += 3;
    solid.edges.push(ring_edge(new_va, low_vertex, low_edge)?);
    solid.edges.push(ring_edge(new_vb, high_vertex, high_edge)?);
    solid.edges.push(EdgeRecord {
        id: seam_edge,
        curve: surface.iso_curve_u(u0).or_refuse(KernelStage::Refine, "iso_curve_u")?,
        t0: new_va,
        t1: new_vb,
        start_vertex_id: low_vertex,
        end_vertex_id: high_vertex,
        degenerate: false,
        name: None,
    });
    let _ = next_id;
    let flat = |u: f64, v: f64| Vec3::new(u, v, 0.0);
    let line = |from: Vec3, to: Vec3, increasing: bool| -> Result<crate::NurbsCurve, KernelRefusal> {
        if increasing { crate::make_line(from, to) } else { crate::make_line(to, from) }.or_refuse(KernelStage::Refine, "make_line")
    };
    let mut rebuilt = face.clone();
    for (coedge, (seam, at, increasing)) in rebuilt.loops[0].coedges.iter_mut().zip(kinds) {
        coedge.forward = increasing;
        if seam {
            coedge.edge_id = seam_edge;
            coedge.pcurve = line(flat(at, new_va), flat(at, new_vb), increasing)?;
        } else {
            let v = if (at - va).abs() <= band_v { new_va } else { new_vb };
            coedge.edge_id = if (at - va).abs() <= band_v { low_edge } else { high_edge };
            coedge.pcurve = line(flat(u0, v), flat(u1, v), increasing)?;
        }
    }
    for shell in &mut solid.shells {
        for existing in &mut shell.faces {
            if existing.id == face.id {
                *existing = rebuilt.clone();
            }
        }
    }
    os_debug!(
        "band-reach lane: source face {} widened to v = [{new_va:.6}, {new_vb:.6}] from [{va:.6}, {vb:.6}]",
        face.id
    );
    Ok(Some(solid))
}

/// `BREP_OFFSET_CURVED_RULED_REACH` (default on; `=0` restores): [`curved_fallshort_reach`].
pub(super) fn curved_ruled_reach_enabled() -> bool {
    switch!("BREP_OFFSET_CURVED_RULED_REACH", true)
}


/// [`fallshort_opening_reach`] for a CURVED opening: how far an inward v-ruled
/// carrier must grow along its rulings, and at which v end, until its offset
/// image crosses the curved opening face it falls short of. `None` where the
/// face is not v-ruled, a ruling never crosses the opening within 12 |d|, or
/// it crosses the opening's surface outside the opening face.
///
/// Cause (a capsule's end shelled open at its dome, 2026-11-06): the side, a
/// cylinder of radius 5 meeting the hemisphere TANGENTIALLY at z = 10, offsets
/// to radius 4, whose rim image at z = 10 lies 1 inside the dome. The planar
/// reach skips a curved opening and `curved_opening_reach_source` declines a
/// u-closed band and any tangent junction, so the shell refused ("stops 1e0
/// short of curved opening face"). The skin is the cylinder of radius 4 run
/// on up to its section with the sphere, at z = 13: the same ruled extension
/// the planar reach asks, measured against the opening's surface instead of
/// its plane. Each station walks its ruling in steps of |d|/8 until the
/// signed distance to the opening (outward normal at the foot) turns
/// positive, then bisects; the worst station wins.
pub(super) fn curved_fallshort_reach(
    source: &BrepSolid,
    face: &FaceRecord,
    source_faces: &[&FaceRecord],
    opening_set: &HashSet<u64>,
    distance: f64,
) -> Result<Option<(bool, f64)>, KernelRefusal> {
    if !curved_ruled_reach_enabled() || distance <= 0.0 || face.surface.is_affine().or_refuse(KernelStage::Refine, "is_affine")? {
        return Ok(None);
    }
    let surface = &face.surface;
    if surface.degree_v != 1 || surface.control_points.iter().any(|row| row.len() != 2) {
        return Ok(None);
    }
    let [u0, u1] = surface.domain_u().or_refuse(KernelStage::Refine, "domain_u")?;
    let [v0, v1] = surface.domain_v().or_refuse(KernelStage::Refine, "domain_v")?;
    let edge_by_id = source.edges.iter().map(|edge| (edge.id, edge)).collect::<HashMap<_, _>>();
    let band = 2e-3f64.max(crate::solid_scale(source) * 5e-5);
    let offsets = face_offsets(face);
    let mut best: Option<(bool, f64)> = None;
    let mut ends = HashSet::default();
    for coedge in face.loops.iter().flat_map(|record| &record.coedges) {
        let Some(edge) = edge_by_id.get(&coedge.edge_id) else {
            continue;
        };
        if edge.degenerate {
            continue;
        }
        let Some((opening, _)) = junction_mate(source_faces, face, coedge.edge_id)
            .filter(|(mate, _)| opening_set.contains(&mate.id))
        else {
            continue;
        };
        if surface_is_planar(&opening.surface, band)? {
            continue;
        }
        let signed = |point: Vec3| -> Option<(f64, Vec2)> {
            let foot = project_point_to_surface(&opening.surface, point).ok()?;
            let outward = face_normal(opening, foot.u, foot.v).ok()?;
            Some((point.sub(foot.point).dot(outward), Vec2 { x: foot.u, y: foot.v }))
        };
        let [p0, p1] = coedge.pcurve.domain().or_refuse(KernelStage::Refine, "domain")?;
        for index in 0..=8 {
            let uv = coedge.pcurve.evaluate(p0 + (p1 - p0) * index as f64 / 8.0).or_refuse(KernelStage::Refine, "evaluate")?;
            let at_v_max = (uv.y - v1).abs() < (uv.y - v0).abs();
            ends.insert(at_v_max);
            let u = uv.x.clamp(u0, u1);
            let (near, far) = if at_v_max { (v0, v1) } else { (v1, v0) };
            let image = |v: f64| offsets.at(u, v, -distance).map(|sample| sample.point).ok();
            let (Some(from), Some(to)) = (image(near), image(far)) else {
                return Ok(None);
            };
            let Ok(direction) = to.sub(from).normalized() else {
                return Ok(None);
            };
            let Some((start, _)) = signed(to) else {
                return Ok(None);
            };
            if start >= -band {
                // This station's image already reaches the opening.
                continue;
            }
            let step = distance / 8.0;
            let mut low = 0.0;
            let mut high = None;
            for count in 1..=96 {
                let t = step * count as f64;
                let Some((side, _)) = signed(to.add(direction.scale(t))) else {
                    return Ok(None);
                };
                if side > 0.0 {
                    high = Some(t);
                    break;
                }
                low = t;
            }
            let Some(mut high) = high else {
                return Ok(None);
            };
            for _ in 0..60 {
                let middle = 0.5 * (low + high);
                match signed(to.add(direction.scale(middle))) {
                    Some((side, _)) if side > 0.0 => high = middle,
                    Some(_) => low = middle,
                    None => return Ok(None),
                }
            }
            // The crossing must lie on the opening FACE, not elsewhere on its
            // surface.
            let Some((_, foot)) = signed(to.add(direction.scale(high))) else {
                return Ok(None);
            };
            if parameter_point_in_face(opening, foot, 1e-6).is_ok_and(|class| class == PolygonClass::Outside) {
                return Ok(None);
            }
            if best.is_none_or(|(_, worst)| high > worst) {
                best = Some((at_v_max, high));
            }
        }
    }
    // One v end only: the extension grows one side per reach.
    if ends.len() > 1 {
        return Ok(None);
    }
    Ok(best)
}
