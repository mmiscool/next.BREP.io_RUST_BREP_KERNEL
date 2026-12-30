//! EMB — Emboss: raise (or sink) the regions a sketch's closed loops mark out
//! on a face, by a height along the face's normal.
//!
//! The sketch is drawn on the face: planar, or on a curved face's unrolled
//! chart (`sketch/face.rs`), so on a cylinder, a cone or an extruded wall the
//! raised shape wraps around the face with its true lengths.
//!
//! # How
//!
//! 1. The face is split along the sketch's curves, exactly as Split Face does
//!    it ([`super::split_face::split_face`]).
//! 2. The regions inside an odd number of loops are the ones to raise: the
//!    outside keeps the face's name and has parity 0, and crossing one of the
//!    sketch's new edges flips the parity, so a ring raises its band and not
//!    its hole, and an island inside the hole raises again.
//! 3. Each such region is thickened along the face's outward normal into a
//!    slab ([`crate::thicken_trimmed_sheet`], the region's own trim loops), and
//!    the slab is united with the solid (emboss) or subtracted from it
//!    (deboss). The slab's base lies exactly on the face; the boolean takes
//!    that coincident face as it is.
//!
//! A face already split (a piece of a Split Face) may be picked in place of a
//! sketch: that one face is raised or sunk.
//!
//! # What is refused
//!
//! * a sketch with open curves (emboss needs closed loops);
//! * a height that would fold the slab: a deboss on a convex face (or an
//!   emboss on a concave one) as deep as the face's radius of curvature;
//! * a slab the thickener splits into several bodies;
//! * a result whose volume moves the wrong way.
//!
//! # Names
//!
//! Emboss is a sweep: its slab's faces are named by the sweep standard
//! ([`common::CapNames`] and [`common::WallNames`]), from the sketch, so they
//! survive regeneration and moving another loop. The top (or floor) of the region
//! of loop `L{k}` of sketch `Sk` is its far cap `{id}:Sk:PROFILE:L{k}_END` (the
//! regions' caps all roll up into the container `{id}:Sk:PROFILE_END`), and the
//! wall standing on the sketch edge `Sk:G{g}` is `{id}:Sk:G{g}_SW`. A picked face
//! `F` gives the cap `{id}:F_END`, a wall on a named edge `X` `{id}:X_SW`, and
//! one on an edge with no name of its own `{id}:EDGE_{n}_SW`. The base side is
//! fused into the face it stands on, so there is no `_START` cap. Old documents'
//! names are brought over on open (`feature_pipeline::naming_update`).

use std::collections::{BTreeMap, BTreeSet, VecDeque};

use crate::feature_pipeline::features::{common, split_face, thicken};
use crate::feature_pipeline::{FeatureContext, FeatureResult};
use crate::{BooleanOperation, BooleanOptions, BrepSolid, FaceRecord};

pub fn execute(ctx: &FeatureContext) -> FeatureResult {
    match build(ctx) {
        Ok(result) => result,
        Err(error) => ctx.fail(name_letters(ctx, error)),
    }
}

/// A refusal about text glyph curves names the letters: every
/// `text:{id}:{contour}` the message mentions (a geometry `G…` or a region
/// `L…`) is looked up in the labels the sketch published, and the letters are
/// said after the message, so a word with one bad letter says which.
fn name_letters(ctx: &FeatureContext, error: String) -> String {
    let Some(profile) = common::first_reference_name(ctx.param("profile")) else {
        return error;
    };
    let prefix = format!("{}:Gtext:", crate::feature_pipeline::canonical_sketch_name(&profile));
    let mut by_contour: BTreeMap<String, &str> = BTreeMap::new();
    for (name, label) in &ctx.scene.path_labels {
        if let Some(gid) = name.strip_prefix(&prefix) {
            // `{id}:{contour}:{span}` -> `{id}:{contour}`
            if let Some((contour, _span)) = gid.rsplit_once(':') {
                by_contour.insert(contour.to_string(), label.as_str());
            }
        }
    }
    let mut letters: Vec<&str> = Vec::new();
    for (at, _) in error.match_indices("text:") {
        let rest = &error[at + "text:".len()..];
        let mut parts = rest.splitn(3, ':');
        let (Some(id), Some(contour)) = (parts.next(), parts.next()) else { continue };
        let contour: String = contour.chars().take_while(char::is_ascii_digit).collect();
        if let Some(label) = by_contour.get(&format!("{id}:{contour}")) {
            if !letters.contains(label) {
                letters.push(label);
            }
        }
    }
    if letters.is_empty() {
        error
    } else {
        format!("{error} [{}]", letters.join("; "))
    }
}

/// Raise (`Emboss`) or sink (`Deboss`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Mode {
    Emboss,
    Deboss,
}

impl Mode {
    fn read(ctx: &FeatureContext) -> Mode {
        match ctx.param("mode").and_then(|value| value.as_str()).map(str::to_uppercase).as_deref() {
            Some("DEBOSS") => Mode::Deboss,
            _ => Mode::Emboss,
        }
    }
}

/// How one Emboss names its slabs' faces.
struct SlabNames {
    /// `{id}:`.
    tag: String,
    /// The profile sketch, for a sketch profile.
    sketch: Option<String>,
    /// The cap base: `{id}:{sketch}:PROFILE`, or `{id}:{face}` for a picked face.
    cap_base: String,
}

impl SlabNames {
    fn new(feature_id: &str, sketch: Option<&str>, profile: &str) -> Self {
        let tag = format!("{feature_id}:");
        let cap_base = match sketch {
            Some(sketch) => format!("{tag}{sketch}:PROFILE"),
            None => format!("{tag}{profile}"),
        };
        Self { tag, sketch: sketch.map(str::to_string), cap_base }
    }

    /// The far cap of the region with loop token `token` (empty: the one
    /// region of a picked face).
    fn cap(&self, token: &str) -> String {
        if token.is_empty() {
            format!("{}_END", self.cap_base)
        } else {
            format!("{}:{token}_END", self.cap_base)
        }
    }

    /// The containers the caps roll up into, for [`common::register_added_grouped`].
    fn containers(&self, caps: Vec<String>) -> Vec<(String, Vec<String>)> {
        let container = format!("{}_END", self.cap_base);
        if caps.is_empty() || caps == [container.clone()] {
            return Vec::new();
        }
        vec![(container, caps)]
    }

    /// The wall standing on the region edge named `edge`: the split's own
    /// edges (`{id}:G{g}`) are the sketch's (`{sketch}:G{g}`).
    fn wall(&self, edge: &str) -> String {
        let own = edge.strip_prefix(&self.tag).zip(self.sketch.as_deref());
        match own {
            Some((rest, sketch)) => common::WallNames::wall(&self.tag, &format!("{sketch}:{rest}")),
            None => common::WallNames::wall(&self.tag, edge),
        }
    }

    /// The `n`th wall on an edge with no name of its own (or one between two
    /// faces, which would not read as one edge's name).
    fn unnamed_wall(&self, n: usize) -> String {
        common::WallNames::wall(&self.tag, &common::WallNames::unnamed_edge(n))
    }
}

/// One region to raise: its face id in the split solid and its name token.
struct Region {
    face_id: u64,
    token: String,
}

fn build(ctx: &FeatureContext) -> Result<FeatureResult, String> {
    let mut result = FeatureResult::empty(ctx.id.clone(), ctx.feature_type.clone());
    let height = match ctx.number("height") {
        Ok(height) if height.is_finite() && height != 0.0 => height.abs(),
        _ => return Ok(result), // No height yet: a soft no-op.
    };
    let mode = Mode::read(ctx);
    let Some(profile) = common::first_reference_name(ctx.param("profile")) else {
        return Ok(result); // Nothing picked yet: a soft no-op.
    };
    let feature_id = if ctx.id.is_empty() { "EMB" } else { ctx.id.as_str() };
    let sketch_name = crate::feature_pipeline::canonical_sketch_name(&profile).to_string();
    let (handle, split, regions, sketch) = if let Some(geometries) = split_face::sketch_geometries(ctx.scene, &profile) {
        if geometries.is_empty() {
            return Err(format!("emboss: sketch {profile} has no model geometry (construction geometry is ignored)"));
        }
        let (handle, face_id) = match split_face::face_holding(ctx.scene, &geometries) {
            Ok(found) => found,
            Err(error) => return Err(off_face_detail(ctx.scene, &geometries)?.unwrap_or_else(|| rename(error))),
        };
        let solid = crate::with_registered_solid_str(handle, |solid| Ok(solid.clone()))?;
        let face_name = solid
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|face| face.id == face_id)
            .and_then(|face| face.name.clone())
            .ok_or("emboss: the sketch's face has no name")?;
        let split = split_face::split_face(&solid, face_id, &geometries, feature_id).map_err(rename)?;
        let regions = odd_regions(&split, &face_name, feature_id)?;
        (handle, split, regions, Some(profile.clone()))
    } else if let Some(face) = ctx.scene.resolve_face(&profile) {
        let solid = crate::with_registered_solid_str(face.handle, |solid| Ok(solid.clone()))?;
        (face.handle, solid, vec![Region { face_id: face.face_id, token: String::new() }], None)
    } else {
        result.unresolved.push(profile);
        return Ok(result);
    };
    let solid_name = ctx
        .scene
        .solids
        .iter()
        .find(|(_, candidate)| **candidate == handle)
        .map(|(name, _)| name.clone())
        .ok_or("emboss: the face's solid has no name in the scene")?;
    let names = SlabNames::new(feature_id, sketch.as_ref().map(|_| sketch_name.as_str()), &profile);
    let out = emboss(&split, &regions, height, mode, &names, keeps_pieces(ctx.params))?;
    if let Some(sketch) = sketch {
        common::consume_sketch(ctx, &sketch, &mut result);
    }
    let caps: Vec<String> = regions.iter().map(|region| names.cap(&region.token)).collect();
    result.added.push(common::register_added_grouped(out, &solid_name, &names.containers(caps)));
    result.removed.push(solid_name);
    Ok(result)
}

/// When no face holds every curve: the face holding the most, and the curves
/// that leave it, by name (so a word with one letter off the face says which
/// letter). `None` when no face holds any curve.
fn off_face_detail(scene: &crate::feature_pipeline::SceneMap, geometries: &[split_face::Geometry]) -> Result<Option<String>, String> {
    let mut probes: Vec<(&str, Vec<crate::Vec3>)> = Vec::new();
    for geometry in geometries {
        let mut points = Vec::new();
        for curve in &geometry.curves {
            let [a, b] = curve.domain()?;
            for t in [0.25, 0.5, 0.75] {
                points.push(curve.evaluate(a + (b - a) * t)?);
            }
        }
        probes.push((geometry.gid.as_str(), points));
    }
    let mut best: Option<(usize, String, Vec<&str>)> = None;
    let mut handles: Vec<(&String, &u32)> = scene.solids.iter().collect();
    handles.sort();
    for (solid_name, handle) in handles {
        let found = crate::with_registered_solid_str(*handle, |solid| {
            let snap = split_face::snap_tolerance(solid);
            let mut found = Vec::new();
            for face in solid.shells.iter().flat_map(|shell| &shell.faces) {
                let off: Vec<&str> = probes
                    .iter()
                    .filter(|(_, points)| !points.iter().all(|p| split_face::on_face(face, *p, snap).unwrap_or(false)))
                    .map(|(gid, _)| *gid)
                    .collect();
                let name = face.name.clone().unwrap_or_else(|| format!("{solid_name} face {}", face.id));
                found.push((probes.len() - off.len(), name, off));
            }
            Ok(found)
        })?;
        for candidate in found {
            if candidate.0 > 0 && best.as_ref().is_none_or(|b| candidate.0 > b.0) {
                best = Some(candidate);
            }
        }
    }
    let Some((_, face, off)) = best else { return Ok(None) };
    // One name per glyph contour (a letter's spans say the same thing), every
    // contour named so each letter is found; other curves, the first few.
    let mut shown: Vec<String> = Vec::new();
    let mut contours: BTreeSet<&str> = BTreeSet::new();
    let mut others = 0usize;
    for gid in &off {
        match gid.strip_prefix("text:").and_then(|rest| rest.rsplit_once(':')) {
            Some((contour, _span)) => {
                if contours.insert(contour) {
                    shown.push(format!("G{gid}"));
                }
            }
            None if others < 4 => {
                others += 1;
                shown.push(format!("G{gid}"));
            }
            None => others += 1,
        }
    }
    let plain = off.iter().filter(|gid| !gid.starts_with("text:")).count();
    let more = if plain > 4 { format!(" and {} more", plain - 4) } else { String::new() };
    Ok(Some(format!(
        "emboss: {}{more} {} off face {face}, which holds the rest of the sketch; every curve must lie on the face to emboss",
        shown.join(", "),
        if off.len() == 1 { "runs" } else { "run" },
    )))
}

/// Split Face's messages, said by Emboss.
fn rename(error: String) -> String {
    match error.strip_prefix("split face: ") {
        Some(rest) => format!("emboss: {rest}"),
        None => format!("emboss: {error}"),
    }
}

/// The pieces of the split face inside an odd number of the sketch's loops.
///
/// The pieces are the faces carrying the split face's name or one derived
/// from it (`{face}:{id}:…`); two pieces meeting at one of the sketch's new
/// edges (`{id}:G…`) lie on opposite sides of a loop. Only loop tokens
/// (`L{k}`) are accepted: a chain or a branch is an open curve.
fn odd_regions(split: &BrepSolid, face_name: &str, feature_id: &str) -> Result<Vec<Region>, String> {
    let prefix = format!("{face_name}:{feature_id}:");
    let pieces: Vec<&FaceRecord> = split
        .shells
        .iter()
        .flat_map(|shell| &shell.faces)
        .filter(|face| face.name.as_deref().is_some_and(|name| name == face_name || name.starts_with(&prefix)))
        .collect();
    for piece in &pieces {
        let name = piece.name.as_deref().unwrap_or_default();
        if let Some(tokens) = name.strip_prefix(&prefix) {
            if tokens.split('.').any(|token| !token.starts_with('L')) {
                return Err("emboss: the sketch has open curves; emboss raises the regions inside closed loops only (use Split Face for open curves)".into());
            }
        }
    }
    let sketch_edge = format!("{feature_id}:G");
    let mut by_edge: BTreeMap<u64, Vec<usize>> = BTreeMap::new();
    for (index, piece) in pieces.iter().enumerate() {
        for coedge in piece.loops.iter().flat_map(|l| &l.coedges) {
            let named = split
                .edges
                .iter()
                .find(|edge| edge.id == coedge.edge_id)
                .and_then(|edge| edge.name.as_deref())
                .is_some_and(|name| name.starts_with(&sketch_edge));
            if named {
                by_edge.entry(coedge.edge_id).or_default().push(index);
            }
        }
    }
    let mut neighbours: Vec<BTreeSet<usize>> = vec![BTreeSet::new(); pieces.len()];
    for sides in by_edge.values() {
        if let [a, b] = sides[..] {
            if a != b {
                neighbours[a].insert(b);
                neighbours[b].insert(a);
            }
        }
    }
    let mut parity: Vec<Option<bool>> = vec![None; pieces.len()];
    let mut queue: VecDeque<usize> = VecDeque::new();
    for (index, piece) in pieces.iter().enumerate() {
        if piece.name.as_deref() == Some(face_name) {
            parity[index] = Some(false);
            queue.push_back(index);
        }
    }
    while let Some(index) = queue.pop_front() {
        let odd = parity[index].expect("queued pieces have a parity");
        for &next in &neighbours[index] {
            match parity[next] {
                None => {
                    parity[next] = Some(!odd);
                    queue.push_back(next);
                }
                Some(other) if other == odd => {
                    return Err("emboss: the sketch's loops cross or touch each other; draw loops that nest or stand apart".into());
                }
                Some(_) => {}
            }
        }
    }
    let mut regions = Vec::new();
    for (index, piece) in pieces.iter().enumerate() {
        match parity[index] {
            Some(true) => regions.push(Region {
                face_id: piece.id,
                token: piece.name.as_deref().and_then(|name| name.strip_prefix(&prefix)).unwrap_or_default().to_string(),
            }),
            Some(false) => {}
            None => return Err("emboss: a region of the sketch is not reached from the face's outside".into()),
        }
    }
    if regions.is_empty() {
        return Err("emboss: the sketch has no closed loop".into());
    }
    Ok(regions)
}

/// Raise or sink each region of `split` by `height` and fold the slabs into it.
fn emboss(split: &BrepSolid, regions: &[Region], height: f64, mode: Mode, names: &SlabNames, marked: bool) -> Result<BrepSolid, String> {
    let mut slabs = Vec::with_capacity(regions.len());
    for region in regions {
        let face = split
            .shells
            .iter()
            .flat_map(|shell| &shell.faces)
            .find(|face| face.id == region.face_id)
            .ok_or("emboss: a region's face is missing from the split solid")?;
        // Along the face's outward normal for an emboss, into the material for
        // a deboss; the thickener's normal is Su × Sv, which is the outward
        // normal only for a `same_sense` face.
        let outward = match mode {
            Mode::Emboss => height,
            Mode::Deboss => -height,
        };
        let thickness = if face.same_sense { outward } else { -outward };
        let factor = check_no_fold(face, thickness, height, mode).map_err(|error| format!("{error} (region {})", region.token))?;
        let loops = thicken::build_trim_loops(face)?;
        // The thickener's closing soundness scan looks for faces that cross
        // and holes that leave their face. On a plane, cylinder or cone, an
        // offset kept to half the tightest radius of curvature in the region
        // (`1 − t·κ ≥ ½`) of loops that neither cross nor touch (the parity
        // refusal in `odd_regions`) can make neither: see
        // `thicken_trimmed_sheet_proved_regular`.
        let analytic = matches!(face.surface.analytic(), Some(crate::AnalyticSurface::Plane { .. }) | Some(crate::AnalyticSurface::RuledRevolution { .. }));
        let thicken = if analytic && factor.is_finite() && factor >= 0.5 { crate::thicken_trimmed_sheet_proved_regular } else { crate::thicken_trimmed_sheet };
        let mut bodies = thicken(&face.surface, &loops, thickness, false)
            .map_err(|error| format!("emboss: region {} could not be thickened: {error}", region.token))?;
        if bodies.len() != 1 {
            return Err(format!("emboss: region {} folds over itself at height {height}: it would come apart in {} pieces", region.token, bodies.len()));
        }
        let mut slab = bodies.remove(0);
        let base = name_slab(&mut slab, face, split, &region.token, names)?;
        slabs.push((region.token.as_str(), slab, base));
    }
    let operation = match mode {
        Mode::Emboss => BooleanOperation::Union,
        Mode::Deboss => BooleanOperation::Subtract,
    };
    let options = BooleanOptions::default();
    let before = brep_topology::solid_mass_properties(split)?.volume;
    // The splice, when it can prove each slab touches the body on its base
    // alone (and has validated what it built); otherwise the booleans. Only an
    // Emboss carrying the `keepPieces` marker: on it the boolean path names
    // every edge as the splice does, where on one saved before the marker its
    // second and later booleans rename base edges that later picks may hold,
    // so a saved document replays as saved.
    let spliced = if marked && splice::enabled() {
        let pieces: Vec<splice::Slab> = regions
            .iter()
            .zip(&slabs)
            .map(|(region, (_, slab, base))| splice::Slab { region: region.face_id, base: *base, solid: slab })
            .collect();
        splice::splice(split, &pieces, mode == Mode::Deboss).ok()
    } else {
        None
    };
    let current = match spliced {
        Some(current) => current,
        None => {
            let mut current = split.clone();
            for (token, slab, _) in &slabs {
                current = crate::boolean_operation(&current, slab, operation, &options)
                    .map_err(|error| format!("emboss: joining region {token} to the solid failed: {error}"))?;
            }
            restore_kept_names(&mut current, split, regions)?;
            let issues: Vec<String> =
                current.validate().into_iter().filter(|issue| issue.severity == "error").map(|issue| issue.message).collect();
            if !issues.is_empty() {
                return Err(format!("emboss: the result does not validate: {}", issues.join("; ")));
            }
            current
        }
    };
    let after = brep_topology::solid_mass_properties(&current)?.volume;
    let grew = after > before;
    if grew != (mode == Mode::Emboss) || snap::too_small(before, after, &slabs) {
        return Err(format!("emboss: the volume went from {before} to {after}, the wrong way; refused"));
    }
    Ok(current)
}

/// Parameter points of `face`: `along` per boundary pcurve, and the points of a
/// `grid` × `grid` lattice over its parameter box that lie inside its trims
/// (even-odd over every loop: inside the outer loop, outside the holes).
fn parameter_samples(face: &FaceRecord, along: usize, grid: usize) -> Result<(Vec<[f64; 2]>, Vec<[f64; 2]>), String> {
    let mut boundary: Vec<Vec<[f64; 2]>> = Vec::new();
    for loop_record in &face.loops {
        let mut polygon = Vec::new();
        for coedge in &loop_record.coedges {
            let [a, b] = coedge.pcurve.domain()?;
            for i in 0..along {
                let p = coedge.pcurve.evaluate(a + (b - a) * i as f64 / along as f64)?;
                polygon.push([p.x, p.y]);
            }
        }
        boundary.push(polygon);
    }
    let edge: Vec<[f64; 2]> = boundary.iter().flatten().copied().collect();
    let (mut low, mut high) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
    for p in &edge {
        for axis in 0..2 {
            low[axis] = low[axis].min(p[axis]);
            high[axis] = high[axis].max(p[axis]);
        }
    }
    let mut interior = Vec::new();
    if !(low[0].is_finite() && low[1].is_finite()) {
        return Ok((edge, interior));
    }
    let inside = |q: [f64; 2]| {
        let mut odd = false;
        for polygon in &boundary {
            for (i, a) in polygon.iter().enumerate() {
                let b = polygon[(i + 1) % polygon.len()];
                if (a[1] > q[1]) != (b[1] > q[1]) && q[0] < a[0] + (q[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1]) {
                    odd = !odd;
                }
            }
        }
        odd
    };
    for i in 1..grid {
        for j in 1..grid {
            let q = [low[0] + (high[0] - low[0]) * i as f64 / grid as f64, low[1] + (high[1] - low[1]) * j as f64 / grid as f64];
            if inside(q) {
                interior.push(q);
            }
        }
    }
    Ok((edge, interior))
}

/// Give the split face's untouched pieces their names back after the
/// booleans. A union or subtract against a solid that already carries several
/// pieces of one carrier can hand every piece of it the same piece's name
/// (with `_1`, `_2` added); each such face lies inside exactly one piece the
/// split made, and takes that piece's name.
fn restore_kept_names(result: &mut BrepSolid, split: &BrepSolid, regions: &[Region]) -> Result<(), String> {
    let raised: BTreeSet<u64> = regions.iter().map(|region| region.face_id).collect();
    let Some(carrier) = split.shells.iter().flat_map(|s| &s.faces).find(|face| raised.contains(&face.id)) else { return Ok(()) };
    let kept: Vec<&FaceRecord> = split
        .shells
        .iter()
        .flat_map(|s| &s.faces)
        .filter(|face| !raised.contains(&face.id) && face.name.is_some() && split_face::same_carrier(&face.surface, &carrier.surface))
        .collect();
    if kept.is_empty() {
        return Ok(());
    }
    let names: BTreeSet<&str> = kept.iter().filter_map(|face| face.name.as_deref()).collect();
    let base = |name: &str| -> String {
        let mut name = name;
        while let Some((stem, tail)) = name.rsplit_once('_') {
            if tail.is_empty() || !tail.bytes().all(|b| b.is_ascii_digit()) || names.contains(name) {
                break;
            }
            name = stem;
        }
        name.to_string()
    };
    let snap = 1e3 * split_face::snap_tolerance(split).max(1e-9);
    let mut owners: Vec<(u64, String)> = Vec::new();
    for face in result.shells.iter().flat_map(|s| &s.faces) {
        let Some(name) = face.name.as_deref() else { continue };
        if !names.contains(base(name).as_str()) {
            continue;
        }
        let (_, interior) = parameter_samples(face, 16, 16)?;
        let Some(&[u, v]) = interior.first() else { continue };
        let point = face.surface.evaluate(u, v)?;
        if let Some(owner) = kept.iter().find(|piece| split_face::on_face(piece, point, snap).unwrap_or(false)).and_then(|piece| piece.name.clone()) {
            owners.push((face.id, owner));
        }
    }
    // A piece the boolean cut in two (a deboss through the wall) leaves two
    // faces in it: those keep the boolean's names rather than share one.
    let mut claims: BTreeMap<&str, usize> = BTreeMap::new();
    for (_, owner) in &owners {
        *claims.entry(owner.as_str()).or_default() += 1;
    }
    let unique: BTreeMap<u64, String> =
        owners.iter().filter(|(_, owner)| claims[owner.as_str()] == 1).map(|(id, owner)| (*id, owner.clone())).collect();
    for face in result.shells.iter_mut().flat_map(|s| &mut s.faces) {
        if let Some(owner) = unique.get(&face.id) {
            face.name = Some(owner.clone());
        }
    }
    Ok(())
}

/// Refuse a height that reaches a centre of curvature of the face over the
/// region: the offset folds there (`1 − t·κ ≤ 0`, κ against Su × Sv).
/// Returns the smallest `1 − t·κ` read.
///
/// The curvature is read IN the region: along its boundary pcurves (where a
/// developable face's tightest curvature over a region lies: a cone's
/// curvature grows toward its apex, and the region's nearest point to the
/// apex is on its boundary) and at the interior points of a grid over the
/// region's parameter box that the boundary encloses.
fn check_no_fold(face: &FaceRecord, thickness: f64, height: f64, mode: Mode) -> Result<f64, String> {
    let (boundary, interior) = parameter_samples(face, 48, 24)?;
    let samples: Vec<[f64; 2]> = boundary.into_iter().chain(interior).collect();
    let mut worst = f64::INFINITY;
    let mut radius = f64::INFINITY;
    for [u, v] in samples {
        let Ok((k1, k2)) = face.surface.principal_curvatures(u, v) else { continue };
        for kappa in [k1, k2] {
            let factor = 1.0 - thickness * kappa;
            if factor < worst {
                worst = factor;
                radius = 1.0 / kappa.abs();
            }
        }
    }
    if worst <= 1e-3 {
        let what = match mode {
            Mode::Emboss => "emboss height",
            Mode::Deboss => "deboss depth",
        };
        return Err(format!("emboss: the {what} {height} reaches the face's centre of curvature (radius {radius:.6}); make it smaller"));
    }
    Ok(worst)
}

/// Name the slab's top (or floor) and walls from the region and the sketch.
///
/// The slab's base lies on the region's carrier; a wall shares an edge with
/// the base; the cap is the face that is neither. A wall is named after the
/// region's edge it stands on.
///
/// Returns the base's face id in the slab.
fn name_slab(slab: &mut BrepSolid, region: &FaceRecord, split: &BrepSolid, token: &str, names: &SlabNames) -> Result<u64, String> {
    let fitted_reach = || snap::base_band(region, split).unwrap_or_else(|| 1e3 * split_face::snap_tolerance(split).max(1e-9));
    let faces = thicken::slab_faces(slab, region, split, fitted_reach).map_err(|error| format!("emboss: {error}"))?;
    let [base] = faces.bases[..] else {
        return Err(format!("emboss: the slab has {} faces on the region's surface, not one", faces.bases.len()));
    };
    let mut face_names: BTreeMap<u64, String> = faces.caps.iter().map(|id| (*id, names.cap(token))).collect();
    for (index, (id, stands_on)) in faces.walls.iter().enumerate() {
        let name = match stands_on.and_then(|edge| edge.name.as_deref()).filter(|name| !name.contains('|')) {
            Some(edge_name) => names.wall(edge_name),
            None => names.unnamed_wall(index + 1),
        };
        face_names.insert(*id, name);
    }
    for face in slab.shells.iter_mut().flat_map(|shell| shell.faces.iter_mut()) {
        if let Some(name) = face_names.get(&face.id) {
            face.name = Some(name.clone());
        }
    }
    Ok(base)
}

/// Context-bar applicability: a selected face (a sketch drawn on it, or a
/// split piece of it).
pub fn context_applicable(probe: &crate::feature_pipeline::SelectionProbe) -> bool {
    probe.faces > 0
}

/// The form-visibility hook ([`crate::feature_pipeline::feature_hidden_params`]):
/// `keepPieces` is a marker, never drawn, so a form editing a Emboss saved
/// without it does not write it.
pub fn hidden_params(_values: &serde_json::Value) -> Vec<&'static str> {
    vec!["keepPieces"]
}

/// Whether this Emboss keeps its pieces apart through later booleans: its
/// `keepPieces` marker read RAW from the stored params, so one saved before
/// the marker existed (no key) keeps the old merge.
pub fn keeps_pieces(input_params: &serde_json::Value) -> bool {
    input_params.get("keepPieces").and_then(serde_json::Value::as_bool) == Some(true)
}

pub fn schema() -> serde_json::Value {
    serde_json::json!({
    "type": "EMB",
    "shortName": "EMB",
    "longName": "Emboss",
    "ribbonPath": "Home/Modeling/Emboss",
    "commandSize": "Compact",
    "displayBuilder": false,
    "inputParamsSchema": {
        "id": {
            "type": "string",
            "default_value": null,
            "hint": "unique identifier for the emboss feature"
        },
        "profile": {
            "type": "reference_selection",
            "selectionFilter": ["SKETCH", "FACE"],
            "multiple": false,
            "default_value": null,
            "hint": "The sketch drawn on the face (a sketch on a curved face is drawn on its unrolled chart), or one face already split out. The regions inside the sketch's closed loops are raised or sunk; a loop inside another makes a hole, and one inside that raises again"
        },
        "mode": {
            "type": "options",
            "label": "Direction",
            "options": ["EMBOSS", "DEBOSS"],
            "default_value": "EMBOSS",
            "hint": "Emboss raises the regions out of the face; Deboss sinks them into it"
        },
        "height": {
            "type": "number",
            "label": "Height",
            "default_value": 1,
            "hint": "How far the regions stand out of the face (or sink into it), along the face's normal"
        },
        "consumeProfileSketch": {
            "type": "boolean",
            "appliesWhen": { "field": "profile", "empty": false },
            "default_value": true,
            "hint": "Hide the sketch once the face is embossed"
        },
        "keepPieces": {
            "type": "boolean",
            "label": "Keep pieces",
            "default_value": true,
            "hint": "Pieces this feature cuts keep their names and stay apart through later booleans that do not cut them. Never drawn: every new Emboss has it; one saved before the field existed has no value and its pieces merge back into one face as they did then (the names its later features picked keep resolving to the same faces)"
        }
    }
})
}

#[path = "emboss_snap.rs"]
mod snap;

#[path = "emboss_splice.rs"]
mod splice;

