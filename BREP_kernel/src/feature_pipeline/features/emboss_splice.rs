//! The splice (`BREP_EMBOSS_SPLICE`, default on; `=0` restores the booleans
//! for every emboss; only an Emboss carrying the `keepPieces` marker, so one
//! saved before it replays its booleans as saved): put a slab into the body
//! by its topology instead of a boolean, when it is proved that the slab
//! touches the body on its base alone.
//!
//! A slab stands on its region R of the split face: its base is R, its walls
//! stand on R's edges and its cap (or floor) is the offset of R. When nothing
//! else of the body comes near the slab, the union (emboss) or subtraction
//! (deboss) is: take R out of the body, and put the walls and the cap in its
//! place, each wall sharing the edge R shared with its neighbour piece. That
//! is what the boolean finds, by imprinting and classifying, in 0.3 to 0.6 s
//! a slab; the splice reads it off the construction.
//!
//! The proof, every part of which must hold for every region (or the feature
//! runs the boolean path, exactly as without the switch):
//!
//! * the face's carrier is a plane, a cylinder or a cone: their offsets are
//!   parallel surfaces, so a slab's cap and walls meet the carrier only along
//!   the base, and two slabs over regions that share no vertex share no point;
//! * every edge of R is shared with one other face, a piece of the same carrier
//!   that is not raised (a region reaching the face's own boundary falls back);
//! * no two regions share a vertex;
//! * no other face of the body comes into the slab's box (the face's control
//!   hull against the slab's sampled extent, grown by its sampling margin);
//! * the slab's base edges match R's edges one for one, and each wall's
//!   parameter curve still lies on its wall against R's edge to the fitting
//!   tolerance of the two fits it joins;
//! * the spliced solid validates.

use std::collections::{BTreeMap, BTreeSet};

use crate::feature_pipeline::features::split_face;
use crate::topology::{EdgeRecord, VertexRecord};
use crate::{BrepSolid, FaceRecord, Vec3};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_EMBOSS_SPLICE", true)
}

/// One slab to splice: the region face it stands on, in the split solid, and
/// its base face, in the slab.
pub(super) struct Slab<'a> {
    pub region: u64,
    pub base: u64,
    pub solid: &'a BrepSolid,
}


/// The spliced solid, or why the slabs cannot be spliced (the caller then runs
/// the boolean path).
pub(super) fn splice(split: &BrepSolid, slabs: &[Slab], deboss: bool) -> Result<BrepSolid, String> {
    let outcome = attempt(split, slabs, deboss);
    outcome.map(|(solid, _)| solid)
}

fn attempt(split: &BrepSolid, slabs: &[Slab], deboss: bool) -> Result<(BrepSolid, f64), String> {
    if slabs.is_empty() {
        return Err("no slab".into());
    }
    if !split.cells.is_empty() {
        return Err("the body has cells".into());
    }
    let faces: Vec<&FaceRecord> = split.shells.iter().flat_map(|shell| &shell.faces).collect();
    let face = |id: u64| faces.iter().copied().find(|face| face.id == id).ok_or_else(|| format!("face {id} is missing"));
    let carrier = &face(slabs[0].region)?.surface;
    match carrier.analytic() {
        Some(crate::AnalyticSurface::Plane { .. }) | Some(crate::AnalyticSurface::RuledRevolution { .. }) => {}
        _ => return Err("the face is not a plane, a cylinder or a cone".into()),
    }
    let pieces: BTreeSet<u64> =
        faces.iter().filter(|face| split_face::same_carrier(&face.surface, carrier)).map(|face| face.id).collect();
    let raised: BTreeSet<u64> = slabs.iter().map(|slab| slab.region).collect();
    if !raised.is_subset(&pieces) {
        return Err("a region is not on the face's carrier".into());
    }
    let mut uses: BTreeMap<u64, Vec<u64>> = BTreeMap::new();
    for face in &faces {
        for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
            uses.entry(coedge.edge_id).or_default().push(face.id);
        }
    }
    let edge = |id: u64| split.edges.iter().find(|edge| edge.id == id).ok_or_else(|| format!("edge {id} is missing"));
    let mut seen_vertices: BTreeSet<u64> = BTreeSet::new();
    for slab in slabs {
        let region = face(slab.region)?;
        let mut own: BTreeSet<u64> = BTreeSet::new();
        for coedge in region.loops.iter().flat_map(|l| &l.coedges) {
            match uses.get(&coedge.edge_id).map(Vec::as_slice) {
                Some([a, b]) => {
                    let other = if *a == region.id { *b } else { *a };
                    if other == region.id || !pieces.contains(&other) || raised.contains(&other) {
                        return Err(format!("region face {}: an edge is shared with a face that is not an untouched piece of the carrier", region.id));
                    }
                }
                _ => return Err(format!("region face {}: an edge is not shared by exactly two faces", region.id)),
            }
            let record = edge(coedge.edge_id)?;
            own.insert(record.start_vertex_id);
            own.insert(record.end_vertex_id);
        }
        if !seen_vertices.is_disjoint(&own) {
            return Err("two regions share a vertex".into());
        }
        seen_vertices.extend(own);
    }
    let snap = split_face::snap_tolerance(split).max(1e-9);
    for slab in slabs {
        let (low, high) = slab_box(slab, snap)?;
        for other in faces.iter().filter(|face| !pieces.contains(&face.id)) {
            let (other_low, other_high) = hull_box(&other.surface)?;
            if (0..3).all(|axis| other_low[axis] <= high[axis] && low[axis] <= other_high[axis]) {
                return Err(format!(
                    "face {} comes into the box of the slab on region face {} ({other_low:?}..{other_high:?} against {low:?}..{high:?})",
                    other.name.as_deref().unwrap_or("?"),
                    slab.region
                ));
            }
        }
    }

    let mut out = split.clone();
    out.mass_properties_cache = Default::default();
    let mut next = largest_id(&out) + 1;
    let scale = crate::solid_scale(split);
    let fit = crate::KernelTolerances::for_scale(scale, 1e-7).intersection_fit;
    let mut worst = 0.0f64;
    for slab in slabs {
        let solid = slab.solid;
        let region = face(slab.region)?;
        let base = solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|face| face.id == slab.base)
            .ok_or("the slab's base is missing")?;
        let base_edges: Vec<u64> = base.loops.iter().flat_map(|l| &l.coedges).map(|c| c.edge_id).collect();
        let region_edges: Vec<&EdgeRecord> =
            region.loops.iter().flat_map(|l| &l.coedges).map(|c| edge(c.edge_id)).collect::<Result<_, _>>()?;
        if base_edges.len() != region_edges.len() || base_edges.iter().collect::<BTreeSet<_>>().len() != base_edges.len() {
            return Err(format!("the slab on region face {} has {} base edges against the region's {}", region.id, base_edges.len(), region_edges.len()));
        }
        let slab_vertex = |id: u64| {
            solid.vertices.iter().find(|vertex| vertex.id == id).map(|vertex| vertex.point).ok_or_else(|| format!("slab vertex {id} is missing"))
        };
        let region_vertex = |id: u64| {
            split.vertices.iter().find(|vertex| vertex.id == id).map(|vertex| vertex.point).ok_or_else(|| format!("vertex {id} is missing"))
        };
        let near = |a: Vec3, b: Vec3| a.sub(b).length() <= 1e3 * snap;
        // Slab base edge -> (region edge, runs the other way).
        let mut edge_map: BTreeMap<u64, (u64, bool)> = BTreeMap::new();
        let mut vertex_map: BTreeMap<u64, u64> = BTreeMap::new();
        let mut taken: BTreeSet<u64> = BTreeSet::new();
        for &id in &base_edges {
            let slab_edge = solid.edges.iter().find(|edge| edge.id == id).ok_or("a slab edge is missing")?;
            let ends = [slab_vertex(slab_edge.start_vertex_id)?, slab_vertex(slab_edge.end_vertex_id)?];
            let at = |record: &EdgeRecord, fraction: f64| record.curve.evaluate(record.t0 + (record.t1 - record.t0) * fraction);
            // The closest region edge, by its worst reading: the ends, and a
            // quarter, half and three quarters along (the midpoint reads the
            // same both ways, and a closed edge's ends coincide). On a large
            // body the snap can hold several short glyph spans, so the first
            // within it is not enough.
            let mut found: Option<(&EdgeRecord, bool, f64)> = None;
            for candidate in &region_edges {
                if taken.contains(&candidate.id) {
                    continue;
                }
                let theirs = [region_vertex(candidate.start_vertex_id)?, region_vertex(candidate.end_vertex_id)?];
                for reversed in [false, true] {
                    let (first, last) = if reversed { (theirs[1], theirs[0]) } else { (theirs[0], theirs[1]) };
                    let mut worst = ends[0].sub(first).length().max(ends[1].sub(last).length());
                    if !(near(ends[0], first) && near(ends[1], last)) {
                        continue;
                    }
                    for fraction in [0.25, 0.5, 0.75] {
                        let other = if reversed { 1.0 - fraction } else { fraction };
                        worst = worst.max(at(slab_edge, fraction)?.sub(at(candidate, other)?).length());
                    }
                    if worst <= 1e3 * snap && found.is_none_or(|(_, _, best)| worst < best) {
                        found = Some((candidate, reversed, worst));
                    }
                }
            }
            let Some((matched, reversed, _)) = found else {
                return Err(format!("a base edge of the slab on region face {} matches no edge of the region", region.id));
            };
            taken.insert(matched.id);
            edge_map.insert(id, (matched.id, reversed));
            let pairs = if reversed {
                [(slab_edge.start_vertex_id, matched.end_vertex_id), (slab_edge.end_vertex_id, matched.start_vertex_id)]
            } else {
                [(slab_edge.start_vertex_id, matched.start_vertex_id), (slab_edge.end_vertex_id, matched.end_vertex_id)]
            };
            for (mine, theirs) in pairs {
                if *vertex_map.entry(mine).or_insert(theirs) != theirs {
                    return Err(format!("a base vertex of the slab on region face {} maps to two vertices", region.id));
                }
            }
        }
        for vertex in &solid.vertices {
            if vertex_map.contains_key(&vertex.id) {
                continue;
            }
            vertex_map.insert(vertex.id, next);
            out.vertices.push(VertexRecord { id: next, point: vertex.point });
            next += 1;
        }
        let mut new_edges: BTreeMap<u64, u64> = BTreeMap::new();
        for slab_edge in &solid.edges {
            if edge_map.contains_key(&slab_edge.id) {
                continue;
            }
            let mut record = slab_edge.clone();
            record.id = next;
            record.start_vertex_id = vertex_map[&slab_edge.start_vertex_id];
            record.end_vertex_id = vertex_map[&slab_edge.end_vertex_id];
            new_edges.insert(slab_edge.id, next);
            out.edges.push(record);
            next += 1;
        }
        let mut added: Vec<FaceRecord> = Vec::new();
        for slab_face in solid.shells.iter().flat_map(|shell| &shell.faces) {
            if slab_face.id == slab.base {
                continue;
            }
            // What each base-edge coedge carries before it is re-pointed: its
            // error against the slab's own edge, plus the region's coedge's
            // error against the region's edge (Split Face's fit), by region edge.
            let mut carried: BTreeMap<u64, f64> = BTreeMap::new();
            for coedge in slab_face.loops.iter().flat_map(|l| &l.coedges) {
                let Some(&(onto, _)) = edge_map.get(&coedge.edge_id) else { continue };
                let slab_edge = solid.edges.iter().find(|edge| edge.id == coedge.edge_id).ok_or("a slab edge is missing")?;
                let own = crate::topology::adaptive_coedge_error(&slab_face.surface, &coedge.pcurve, &slab_edge.curve, slab_edge, coedge.forward, fit)?;
                let region_edge = edge(onto)?;
                let region_coedge = region.loops.iter().flat_map(|l| &l.coedges).find(|c| c.edge_id == onto).ok_or("a region coedge is missing")?;
                let theirs = crate::topology::adaptive_coedge_error(&region.surface, &region_coedge.pcurve, &region_edge.curve, region_edge, region_coedge.forward, fit)?;
                carried.insert(onto, own + theirs);
            }
            let mut face = slab_face.clone();
            face.id = next;
            next += 1;
            for loop_record in &mut face.loops {
                loop_record.id = next;
                next += 1;
                for coedge in &mut loop_record.coedges {
                    coedge.id = next;
                    next += 1;
                    if let Some(&(onto, reversed)) = edge_map.get(&coedge.edge_id) {
                        coedge.edge_id = onto;
                        coedge.forward ^= reversed;
                    } else {
                        coedge.edge_id = *new_edges.get(&coedge.edge_id).ok_or("a slab coedge's edge is missing")?;
                    }
                }
            }
            if deboss {
                crate::orientation::flip_face_orientation(&mut face).map_err(|error| error.to_string())?;
            }
            // Each wall's parameter curve against the region's edge it now
            // stands on. The slab's base edge and the region's edge are two
            // fits of one trim curve (the thickener's image and Split Face's),
            // each made to the fitting tolerance, so they may part by twice
            // it; on top of that, what each coedge already carried against its
            // own edge.
            for coedge in face.loops.iter().flat_map(|l| &l.coedges) {
                if !taken.contains(&coedge.edge_id) {
                    continue;
                }
                let onto = edge(coedge.edge_id)?;
                let error = crate::topology::adaptive_coedge_error(&face.surface, &coedge.pcurve, &onto.curve, onto, coedge.forward, fit)?;
                let carried = carried.get(&coedge.edge_id).copied().unwrap_or(0.0);
                if !(error <= 2.0 * fit + carried) {
                    return Err(format!(
                        "a wall's parameter curve is {error:e} off the region's edge (fitting tolerance {fit:e}; the slab's and the region's fits carried {carried:e})"
                    ));
                }
                worst = worst.max(error);
            }
            added.push(face);
        }
        // Wall faces that share a name (one region edge the thickener walled
        // in several faces) are told apart as the boolean tells apart the
        // fragments of one face: the first keeps the name, later ones take
        // `_1`, `_2` (csg assemble), so a document reads the same names
        // whichever path built it.
        let mut used: BTreeSet<String> = out.shells.iter().flat_map(|shell| &shell.faces).filter(|face| face.id != slab.region).filter_map(|face| face.name.clone()).collect();
        for face in &mut added {
            let Some(base) = face.name.clone() else { continue };
            if used.insert(base.clone()) {
                continue;
            }
            let mut suffix = 1usize;
            let name = loop {
                let candidate = format!("{base}_{suffix}");
                if used.insert(candidate.clone()) {
                    break candidate;
                }
                suffix += 1;
            };
            face.name = Some(name);
        }
        let shell = out
            .shells
            .iter_mut()
            .find(|shell| shell.faces.iter().any(|face| face.id == slab.region))
            .ok_or("the region's shell is missing")?;
        shell.faces.retain(|face| face.id != slab.region);
        shell.faces.extend(added);
    }
    let issues: Vec<String> = out.validate().into_iter().filter(|issue| issue.severity == "error").map(|issue| issue.message).collect();
    if !issues.is_empty() {
        return Err(format!("the spliced solid does not validate: {}", issues.join("; ")));
    }
    Ok((out, worst))
}

/// The largest id any record of `solid` uses.
fn largest_id(solid: &BrepSolid) -> u64 {
    let mut largest = solid.id;
    largest = largest.max(solid.vertices.iter().map(|v| v.id).max().unwrap_or(0));
    largest = largest.max(solid.edges.iter().map(|e| e.id).max().unwrap_or(0));
    for shell in &solid.shells {
        largest = largest.max(shell.id);
        for face in &shell.faces {
            largest = largest.max(face.id);
            for loop_record in &face.loops {
                largest = largest.max(loop_record.id);
                largest = largest.max(loop_record.coedges.iter().map(|c| c.id).max().unwrap_or(0));
            }
        }
    }
    largest
}

/// The box of a surface's control hull: it holds the whole surface, so every
/// face on it.
fn hull_box(surface: &crate::NurbsSurface) -> Result<([f64; 3], [f64; 3]), String> {
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    for control in surface.control_points.iter().flatten() {
        let point = control.point()?;
        for (axis, value) in [point.x, point.y, point.z].into_iter().enumerate() {
            low[axis] = low[axis].min(value);
            high[axis] = high[axis].max(value);
        }
    }
    Ok((low, high))
}

/// The slab's extent: its edges sampled over their own parameter range (an
/// edge may ride a longer curve), grown by half the sample step (the most an
/// arc sampled at least twice per radius bows out between samples); and each
/// face sampled on a lattice
/// over its parameter box, the points inside its trims taken, grown by the
/// most a face can bow out within one lattice cell (d²·κ/8 over the cell's
/// diagonal d, at twice the largest sampled curvature), plus the snap.
fn slab_box(slab: &Slab, snap: f64) -> Result<([f64; 3], [f64; 3]), String> {
    const GRID: usize = 16;
    let mut low = [f64::INFINITY; 3];
    let mut high = [f64::NEG_INFINITY; 3];
    let mut take = |point: Vec3| {
        for (axis, value) in [point.x, point.y, point.z].into_iter().enumerate() {
            low[axis] = low[axis].min(value);
            high[axis] = high[axis].max(value);
        }
    };
    const ALONG: usize = 64;
    let mut margin = 0.0f64;
    for edge in &slab.solid.edges {
        let mut previous: Option<Vec3> = None;
        for k in 0..=ALONG {
            let point = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * k as f64 / ALONG as f64)?;
            take(point);
            if let Some(previous) = previous {
                margin = margin.max(0.5 * previous.sub(point).length());
            }
            previous = Some(point);
        }
    }
    for face in slab.solid.shells.iter().flat_map(|shell| &shell.faces) {
        let (boundary, interior) = super::parameter_samples(face, GRID, GRID)?;
        for [u, v] in &interior {
            take(face.surface.evaluate(*u, *v)?);
        }
        // The lattice cell: the parameter box of the trims, cut GRID ways.
        let (mut box_low, mut box_high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
        for p in &boundary {
            for axis in 0..2 {
                box_low[axis] = box_low[axis].min(p[axis]);
                box_high[axis] = box_high[axis].max(p[axis]);
            }
        }
        let cell = [(box_high[0] - box_low[0]) / GRID as f64, (box_high[1] - box_low[1]) / GRID as f64];
        let mut diagonal = 0.0f64;
        let mut kappa = 0.0f64;
        for i in 0..GRID {
            for j in 0..GRID {
                let (u, v) = (box_low[0] + cell[0] * i as f64, box_low[1] + cell[1] * j as f64);
                let corner = face.surface.evaluate(u, v)?;
                let across = face.surface.evaluate(u + cell[0], v + cell[1])?;
                diagonal = diagonal.max(corner.sub(across).length());
                if let Ok((k1, k2)) = face.surface.principal_curvatures(u, v) {
                    kappa = kappa.max(k1.abs()).max(k2.abs());
                }
            }
        }
        margin = margin.max(diagonal * diagonal * 2.0 * kappa / 8.0);
    }
    let grow = margin + 1e3 * snap;
    Ok((low.map(|value| value - grow), high.map(|value| value + grow)))
}
