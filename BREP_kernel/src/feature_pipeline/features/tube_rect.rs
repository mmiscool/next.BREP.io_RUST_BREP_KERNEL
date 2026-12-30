//! TU — Tube with a RECTANGULAR section (`section: "Rectangle"`): a strip, a
//! busbar, a gull-wing lead, a hollow box section — one feature from a path of
//! lines (and planar arcs), with true bends and no sketch tangencies.
//!
//! # Frame
//!
//! A rectangle has an orientation a circle does not, so the path must fix a
//! PLANE. Its normal `N` comes from the sketch the path was drawn in (the
//! frame the sketch publishes under its id) when every point of the path lies
//! in that sketch's plane; a path of solid edges takes the plane its points
//! span, with `N` turned so that its first corner turns LEFT. A path that
//! spans no plane (one straight solid edge, or collinear edges) and a path
//! that is not planar are refused: the twist rule for a 3D path is a later
//! decision, never a guess.
//!
//! The DIRECTION of travel `T` is the path as drawn: the first selected
//! edge's, start to end, carried along the chain. There is no flip: reversing
//! the direction only swaps Left for Right, which the anchor already offers. At every point of
//! the path the section's two axes are `L = N × T` — "left of the path", as
//! seen looking down the plane normal along the direction of travel — and `N`
//! itself, "above". The section occupies `a ∈ [aMin, aMax]` along `L` and
//! `b ∈ [bMin, bMax]` along `N`:
//!
//! | anchor | range |
//! |---|---|
//! | in plane Centre / Left of path / Right of path | `[-t/2, t/2]` / `[0, t]` / `[-t, 0]` |
//! | normal Centre / Above / Below | `[-w/2, w/2]` / `[0, w]` / `[-w, 0]` |
//!
//! then shifted by `offsetInPlane` (toward the left) and `offsetNormal`
//! (upward). "Left of path" means the STRIP lies left of the path: the path
//! runs along the strip's right face. `t` is `thickness` (in the plane, so a
//! bend bends across it) and `w` is `width` (along the normal).
//!
//! # Pieces, exact and sewn
//!
//! The run is built the way the round bend lane builds it: one exact solid per
//! piece, interior caps dropped, rims sewn ([`crate::sew_solid`]), never a
//! boolean between pieces.
//!
//! - A STRAIGHT piece with sharp corners (`cornerRadius` 0) is the in-plane
//!   quadrilateral between its two end planes, extruded along `N` by the width.
//!   Its end planes are square to the path at a free end or a bend, and the
//!   corner's bisector plane at a MITRE — the plane every point of which the
//!   two legs reach together, so two mitred legs share their rim exactly.
//! - A straight piece with rounded corners is the rounded section extruded
//!   along `T`; a mitre with rounded corners is refused.
//! - A BEND (`bendRadius` > 0 at a corner between two lines, or at a corner
//!   where an arc meets at an angle: there the bend is tangent to both and
//!   trims them back, and with `bendRadius` 0 such a corner is refused, since
//!   no mitre cuts across an arc) and an ARC of the
//!   path are the section revolved about the arc's axis: planes top and bottom,
//!   surfaces of revolution of a line inside and outside (cylinders).
//!
//! `bendRadius` is the radius of the PATH at a corner. The section reaches
//! `R − s·a` from the bend's centre at offset `a` (`s` = +1 when the bend turns
//! left), so each bend's inner radius follows from the side the strip is on,
//! and one at or below zero is refused with its numbers.
//!
//! # Face names
//!
//! `{id}_START` and `{id}_END` are the free end caps. Each path edge `k` (in
//! walking order from 0) names its faces `{id}:SEG{k}:Left_SW`, `Right`, `Top`
//! and `Bottom`, each corner bend `j` its faces `{id}:BEND{j}:…` the same way,
//! and rounded corners are `C0` (bottom left), `C1` (top left), `C2` (top
//! right) and `C3` (bottom right).
//!
//! # A box tube
//!
//! There is no wall: a hollow box section is a second, smaller Tube on the
//! SAME path subtracted from the first (its `boolean`). The path is not
//! consumed by a tube, so the second one resolves it as the first did.

use crate::feature_pipeline::features::common;
use crate::feature_pipeline::{FeatureContext, FeatureRefusal, FeatureResult};
use crate::{make_arc, make_line, revolve_profile_brep_named_seamed, sew_solid, BrepSolid, NurbsCurve, Vec3};

/// The section option that selects this lane.
pub(super) const SECTION_RECTANGLE: &str = "Rectangle";
pub(super) const SECTION_ROUND: &str = "Round";
pub(super) const IN_PLANE_ANCHORS: [&str; 3] = ["Centre", "Left of path", "Right of path"];
pub(super) const NORMAL_ANCHORS: [&str; 3] = ["Centre", "Above", "Below"];

/// A side of a rectangular tube: `{body}:{label}:{role}_SW`, `label` the path
/// edge or bend it runs along (`SEG{k}`, `BEND{j}`).
pub(crate) fn side_face_name(body: &str, label: &str, role: &str) -> String {
    common::WallNames::segment_wall(&format!("{body}:"), label, role)
}

/// A rectangular tube's free end: `{body}_START`, `{body}_END`.
pub(crate) fn end_face_name(body: &str, end: bool) -> String {
    format!("{body}{}", if end { "_END" } else { "_START" })
}

/// Marker prefix of a piece's end cap until the stitch decides whether it is a
/// free end (renamed) or interior (dropped).
const CAP_MARK: &str = "\u{1}cap:";

/// The section, in the `(a, b)` coordinates of the path frame `(L, N)`.
#[derive(Clone, Copy, Debug)]
struct Section {
    a_min: f64,
    a_max: f64,
    b_min: f64,
    b_max: f64,
    corner: f64,
}

/// One oriented element of the walked path.
#[derive(Clone, Debug)]
enum Element {
    Line { start: Vec3, end: Vec3 },
    Arc(ArcPiece),
}

/// A circular arc of the path, oriented the way the chain walks it: it turns
/// about `axis` (right hand) through `angle` from `start` to `end`.
#[derive(Clone, Copy, Debug)]
struct ArcPiece {
    start: Vec3,
    end: Vec3,
    centre: Vec3,
    radius: f64,
    axis: Vec3,
    angle: f64,
}

impl ArcPiece {
    fn tangent_at(&self, point: Vec3) -> Result<Vec3, String> {
        Ok(self.axis.cross(point.sub(self.centre)).normalized()?)
    }
}

impl Element {
    fn start(&self) -> Vec3 {
        match self {
            Element::Line { start, .. } => *start,
            Element::Arc(arc) => arc.start,
        }
    }
    fn end(&self) -> Vec3 {
        match self {
            Element::Line { end, .. } => *end,
            Element::Arc(arc) => arc.end,
        }
    }
    fn tangent_in(&self) -> Result<Vec3, String> {
        match self {
            Element::Line { start, end } => Ok(end.sub(*start).normalized()?),
            Element::Arc(arc) => arc.tangent_at(arc.start),
        }
    }
    fn tangent_out(&self) -> Result<Vec3, String> {
        match self {
            Element::Line { start, end } => Ok(end.sub(*start).normalized()?),
            Element::Arc(arc) => arc.tangent_at(arc.end),
        }
    }
}

/// An end of a straight piece: the plane it is cut by, through `point` with
/// normal `normal` (the path tangent at a square end, the corner bisector at a
/// mitre).
#[derive(Clone, Copy, Debug)]
struct EndPlane {
    point: Vec3,
    normal: Vec3,
    mitre: bool,
}

/// One piece of the run, ready to become a solid.
#[derive(Clone, Debug)]
enum Piece {
    Straight {
        /// A point of the path line and its unit direction.
        origin: Vec3,
        tangent: Vec3,
        head: EndPlane,
        tail: EndPlane,
        label: String,
    },
    Revolved {
        entry: Vec3,
        tangent: Vec3,
        centre: Vec3,
        axis: Vec3,
        angle: f64,
        label: String,
    },
}

/// What the dialog's viewport preview draws: the section outline on the first
/// edge, the direction of travel, and which side is which.
#[derive(Clone, Debug)]
struct Preview {
    origin: Vec3,
    tangent: Vec3,
    left: Vec3,
    normal: Vec3,
    section: Section,
}

impl Preview {
    fn to_json(&self) -> serde_json::Value {
        let s = &self.section;
        let at = |a: f64, b: f64| {
            let p = self.origin.add(self.left.scale(a)).add(self.normal.scale(b));
            serde_json::json!([p.x, p.y, p.z])
        };
        let size = (s.a_max - s.a_min).max(s.b_max - s.b_min);
        let v = |p: Vec3| serde_json::json!([p.x, p.y, p.z]);
        serde_json::json!({
            "origin": v(self.origin),
            "tangent": v(self.tangent),
            "left": v(self.left),
            "normal": v(self.normal),
            "size": size,
            // The four sides as segments, each from its start corner to its end
            // corner, keyed by the face name suffix they become.
            "sides": {
                "Left": [at(s.a_max, s.b_min), at(s.a_max, s.b_max)],
                "Right": [at(s.a_min, s.b_min), at(s.a_min, s.b_max)],
                "Top": [at(s.a_min, s.b_max), at(s.a_max, s.b_max)],
                "Bottom": [at(s.a_min, s.b_min), at(s.a_max, s.b_min)],
            },
        })
    }
}

fn choice(ctx: &FeatureContext, key: &str, options: &[&str]) -> Result<String, String> {
    let value = ctx
        .param(key)
        .and_then(serde_json::Value::as_str)
        .map(str::trim)
        .filter(|text| !text.is_empty())
        .unwrap_or(options[0]);
    options
        .iter()
        .find(|option| option.eq_ignore_ascii_case(value))
        .map(|option| option.to_string())
        .ok_or_else(|| format!("tube: `{key}` must be one of {}, found \"{value}\"", options.join(", ")))
}

fn number(ctx: &FeatureContext, key: &str, default: f64) -> Result<f64, String> {
    match common::optional_number(ctx, key)? {
        Some(value) if value.is_finite() => Ok(value),
        Some(value) => Err(format!("tube: `{key}` is not a finite number ({value})")),
        None => Ok(default),
    }
}

/// The section's dimensions and anchor, read and checked.
fn read_section(ctx: &FeatureContext) -> Result<Section, String> {
    let width = number(ctx, "width", f64::NAN)?;
    let thickness = number(ctx, "thickness", f64::NAN)?;
    if !(width > 0.0) || !(thickness > 0.0) {
        return Err(format!(
            "tube: a rectangular section needs a positive width and thickness (width {width}, thickness {thickness})"
        ));
    }
    let corner = number(ctx, "cornerRadius", 0.0)?;
    if corner < 0.0 {
        return Err(format!("tube: corner radius cannot be negative ({corner})"));
    }
    let smaller = width.min(thickness);
    if corner > 0.0 && 2.0 * corner >= smaller - 1e-12 {
        return Err(format!(
            "tube: a corner radius of {corner} does not fit the section (it must be under half of {smaller}, the smaller of width {width} and thickness {thickness})"
        ));
    }
    let in_plane = choice(ctx, "anchorInPlane", &IN_PLANE_ANCHORS)?;
    let normal = choice(ctx, "anchorNormal", &NORMAL_ANCHORS)?;
    let offset_in_plane = number(ctx, "offsetInPlane", 0.0)?;
    let offset_normal = number(ctx, "offsetNormal", 0.0)?;
    let (a_min, a_max) = match in_plane.as_str() {
        "Left of path" => (0.0, thickness),
        "Right of path" => (-thickness, 0.0),
        _ => (-thickness / 2.0, thickness / 2.0),
    };
    let (b_min, b_max) = match normal.as_str() {
        "Above" => (0.0, width),
        "Below" => (-width, 0.0),
        _ => (-width / 2.0, width / 2.0),
    };
    Ok(Section {
        a_min: a_min + offset_in_plane,
        a_max: a_max + offset_in_plane,
        b_min: b_min + offset_normal,
        b_max: b_max + offset_normal,
        corner,
    })
}

/// The rectangular lane's whole feature: `ctx.fail` carries the refusal, with
/// the preview attached whenever the frame was found, so the dialog still
/// shows which side is which while the user fixes the numbers.
pub(super) fn execute(ctx: &FeatureContext) -> FeatureResult {
    let mut preview: Option<Preview> = None;
    let mut result = match build(ctx, &mut preview) {
        Ok(result) => result,
        Err(error) => ctx.fail(error),
    };
    if let Some(preview) = preview {
        let mut persistent = match ctx.persistent {
            serde_json::Value::Object(map) => serde_json::Value::Object(map.clone()),
            _ => serde_json::json!({}),
        };
        persistent["tubeSection"] = preview.to_json();
        result.persistent_data = Some(persistent);
    }
    result
}

fn build(ctx: &FeatureContext, preview: &mut Option<Preview>) -> Result<FeatureResult, FeatureRefusal> {
    let section = read_section(ctx)?;
    let bend = number(ctx, "bendRadius", 0.0)?;
    if bend < 0.0 {
        return Err(format!("tube: bend radius cannot be negative ({bend})").into());
    }

    let (curves, whole_sketches) = super::resolve_path_picks(ctx)?;
    let band = super::edge::path_resolution(&curves);
    let mut segments: Vec<super::Segment> = Vec::with_capacity(curves.len());
    for curve in &curves {
        // The fold-over radius is the round lane's: a rectangle checks its own
        // bend radii below, so the classification is asked with no radius.
        match super::classify_edge(curve, 1e-300, band)? {
            super::PathEdge::Open(segment) => segments.push(segment),
            super::PathEdge::Ring(_) => {
                return Err("tube: a closed edge is not built with a rectangular section; select open edges".into())
            }
        }
    }
    let (nodes, edge_nodes) = super::build_graph(&segments);
    let components = super::connected_components(&edge_nodes, nodes.len());
    if components.len() > 1 {
        if let Some(sketch) = whole_sketches.first() {
            // A picked sketch is ONE path or it is refused (owner 2026-12-07):
            // separate pieces are a gap in the drawing or geometry apart from it.
            return Err(format!(
                "tube: the sketch `{sketch}` is not one path: its geometry falls into {} separate pieces (a gap between two edges, or geometry apart from the path); join the edges or pick the path's edges instead",
                components.len()
            )
            .into());
        }
    }
    let sketch_normal = sketch_frame(ctx);

    let name = if ctx.id.is_empty() { "Tube" } else { ctx.id.as_str() };
    let multi = components.len() > 1;
    let mut bodies: Vec<(String, BrepSolid)> = Vec::with_capacity(components.len());
    for (index, component) in components.iter().enumerate() {
        let body_name = if multi { format!("{name}[{index}]") } else { name.to_string() };
        let elements = walk(&segments, component, &nodes, &edge_nodes)?;
        let normal = plane_normal(&elements, sketch_normal)?;
        orient_arcs(&elements, normal)?;
        let first_tangent = elements[0].tangent_in()?;
        if index == 0 {
            *preview = Some(Preview {
                origin: elements[0].start(),
                tangent: first_tangent,
                left: normal.cross(first_tangent).normalized()?,
                normal,
                section,
            });
        }
        let pieces = pieces(&elements, normal, bend, &section)?;
        let solid = sewn_run(&pieces, normal, &section, &body_name)?;
        bodies.push((body_name, solid));
    }
    Ok(common::finalize_solids(ctx, bodies))
}

/// The unit normal of the sketch the path was drawn in, when its first
/// reference names a sketch (or a geometry of one) that published a frame.
fn sketch_frame(ctx: &FeatureContext) -> Option<(Vec3, Vec3)> {
    let names = common::reference_names(ctx.param("path"));
    let first = names.first()?;
    let base = first.split(':').next().unwrap_or(first);
    let frame = ctx.scene.resolve_frame(first).or_else(|| ctx.scene.resolve_frame(base))?;
    Some((frame.origin, frame.z_axis.normalized().ok()?))
}

/// The component's edges as ONE oriented open chain: the first selected edge
/// runs start to end. A junction of three or more
/// edges, and a closed loop, are refused.
fn walk(
    segments: &[super::Segment],
    component: &[usize],
    nodes: &[Vec3],
    edge_nodes: &[(usize, usize)],
) -> Result<Vec<Element>, String> {
    let mut degree: std::collections::HashMap<usize, usize> = std::collections::HashMap::new();
    for &edge in component {
        let (a, b) = edge_nodes[edge];
        *degree.entry(a).or_default() += 1;
        *degree.entry(b).or_default() += 1;
    }
    if let Some((&node, &count)) = degree.iter().find(|entry| *entry.1 > 2) {
        let p = nodes[node];
        return Err(format!(
            "tube: {count} edges meet at ({:.4}, {:.4}, {:.4}); a rectangular section follows one path without branches",
            p.x, p.y, p.z
        ));
    }
    let Some(start) = component
        .iter()
        .flat_map(|&edge| [edge_nodes[edge].0, edge_nodes[edge].1])
        .filter(|node| degree[node] == 1)
        .min()
    else {
        return Err("tube: the path is a closed loop; a rectangular section needs a path with two free ends".into());
    };
    // Walk from `start`.
    let mut order: Vec<(usize, bool)> = Vec::with_capacity(component.len());
    let mut used = std::collections::HashSet::new();
    let mut node = start;
    while let Some(&edge) = component.iter().find(|&&edge| {
        !used.contains(&edge) && (edge_nodes[edge].0 == node || edge_nodes[edge].1 == node)
    }) {
        used.insert(edge);
        let forward = edge_nodes[edge].0 == node;
        order.push((edge, forward));
        node = if forward { edge_nodes[edge].1 } else { edge_nodes[edge].0 };
    }
    // The first selected edge (lowest index) runs start to end.
    let first = *component.iter().min().expect("non-empty component");
    let first_forward = order.iter().find(|(edge, _)| *edge == first).map(|(_, f)| *f).unwrap_or(true);
    if !first_forward {
        order.reverse();
        for entry in &mut order {
            entry.1 = !entry.1;
        }
    }
    order
        .iter()
        .map(|&(edge, forward)| {
            let segment = &segments[edge];
            let (start, end) = if forward { (segment.start, segment.end) } else { (segment.end, segment.start) };
            match &segment.curve {
                None => Ok(Element::Line { start, end }),
                Some(curve) => circular_arc(curve, start, end).map(Element::Arc),
            }
        })
        .collect()
}

/// A curved edge as a circular arc from `start` to `end`, or a refusal: a
/// rectangle follows lines and arcs of circles only.
fn circular_arc(curve: &NurbsCurve, start: Vec3, end: Vec3) -> Result<ArcPiece, String> {
    let [t0, t1] = curve.domain()?;
    let samples: Vec<Vec3> = (0..=16)
        .map(|i| curve.evaluate(t0 + (t1 - t0) * i as f64 / 16.0))
        .collect::<Result<_, _>>()?;
    let mid = samples[8];
    let (p, q, r) = (samples[0], mid, samples[16]);
    // Circumcentre of p, q, r.
    let (u, v) = (q.sub(p), r.sub(p));
    let w = u.cross(v);
    let w2 = w.dot(w);
    let not_arc = || "tube: a rectangular section follows lines and arcs of circles only; a spline or other curve in the path is refused".to_string();
    if w2 <= 1e-24 {
        return Err(not_arc());
    }
    let centre = p.add(
        v.cross(w).scale(u.dot(u)).add(w.cross(u).scale(v.dot(v))).scale(1.0 / (2.0 * w2)),
    );
    let radius = p.sub(centre).length();
    let normal = w.normalized()?;
    let tolerance = 1e-7 * radius.max(1.0);
    if samples.iter().any(|s| (s.sub(centre).length() - radius).abs() > tolerance || s.sub(centre).dot(normal).abs() > tolerance) {
        return Err(not_arc());
    }
    // Oriented from `start`: the axis that turns `start` toward the samples.
    let forward = samples[0].sub(start).length() <= samples[16].sub(start).length();
    let toward = if forward { samples[1] } else { samples[15] };
    let r0 = start.sub(centre);
    let axis = r0.cross(toward.sub(start)).normalized()?;
    let r1 = end.sub(centre);
    let mut angle = r0.cross(r1).dot(axis).atan2(r0.dot(r1));
    if angle <= 1e-12 {
        angle += std::f64::consts::TAU;
    }
    Ok(ArcPiece { start, end, centre, radius, axis, angle })
}

/// The plane normal `N` of a chain: the sketch's when the chain lies in the
/// sketch plane, else the plane the chain spans turned so its first corner
/// turns left. Refused when the chain spans no plane or leaves it.
fn plane_normal(elements: &[Element], sketch: Option<(Vec3, Vec3)>) -> Result<Vec3, String> {
    let mut points: Vec<Vec3> = Vec::new();
    for element in elements {
        points.push(element.start());
        if let Element::Arc(arc) = element {
            // The arc's quarter points keep an arc-only path planar-checked.
            for i in 1..4 {
                let turn = arc.angle * i as f64 / 4.0;
                let r = arc.start.sub(arc.centre);
                let rotated = r.scale(turn.cos()).add(arc.axis.cross(r).scale(turn.sin()));
                points.push(arc.centre.add(rotated));
            }
        }
    }
    points.push(elements.last().expect("non-empty chain").end());
    let scale = points.iter().map(|p| p.sub(points[0]).length()).fold(0.0, f64::max).max(1.0);
    let tolerance = 1e-7 * scale;
    let on_plane = |origin: Vec3, normal: Vec3| points.iter().all(|p| p.sub(origin).dot(normal).abs() <= tolerance);
    if let Some((origin, normal)) = sketch {
        if on_plane(origin, normal) {
            return Ok(normal);
        }
    }
    // The plane the points span: the farthest point from the first, then the
    // point farthest from that line.
    let p0 = points[0];
    let p1 = *points.iter().max_by(|a, b| a.sub(p0).length().total_cmp(&b.sub(p0).length())).expect("points");
    let axis = p1.sub(p0);
    let p2 = *points
        .iter()
        .max_by(|a, b| a.sub(p0).cross(axis).length().total_cmp(&b.sub(p0).cross(axis).length()))
        .expect("points");
    let spanned = axis.cross(p2.sub(p0));
    if spanned.length() <= tolerance * axis.length().max(1.0) {
        return Err("tube: a straight path does not fix which way the rectangle faces; draw the path in a sketch, whose plane sets it".into());
    }
    let mut normal = spanned.normalized()?;
    if !on_plane(p0, normal) {
        return Err("tube: the path is not planar; a rectangular section follows a path in one plane (a twisting rule for 3D paths is not offered)".into());
    }
    // First corner (or first arc) turns left.
    for pair in elements.windows(2) {
        let turn = pair[0].tangent_out()?.cross(pair[1].tangent_in()?);
        if turn.length() > 1e-9 {
            if turn.dot(normal) < 0.0 {
                normal = normal.scale(-1.0);
            }
            return Ok(normal);
        }
    }
    if let Some(Element::Arc(arc)) = elements.iter().find(|e| matches!(e, Element::Arc(_))) {
        if arc.axis.dot(normal) < 0.0 {
            normal = normal.scale(-1.0);
        }
    }
    Ok(normal)
}

/// Every arc must turn about the plane normal.
fn orient_arcs(elements: &[Element], normal: Vec3) -> Result<(), String> {
    for element in elements.iter() {
        if let Element::Arc(arc) = element {
            if arc.axis.cross(normal).length() > 1e-7 {
                return Err("tube: an arc of the path leaves the path's plane".into());
            }
        }
    }
    Ok(())
}

/// The run's pieces: straight pieces between their end planes, a revolved
/// piece per arc of the path and per bend.
fn pieces(elements: &[Element], normal: Vec3, bend: f64, section: &Section) -> Result<Vec<Piece>, String> {
    // A corner where an arc meets at an angle is rounded by trimming the
    // elements on both sides, so the walk works on its own copy.
    let mut elements: Vec<Element> = elements.to_vec();
    let count = elements.len();
    // Per element: its head and tail cut, and what follows its tail.
    let mut heads: Vec<Option<EndPlane>> = vec![None; count];
    let mut tails: Vec<Option<EndPlane>> = vec![None; count];
    let mut trims: Vec<(f64, f64)> = vec![(0.0, 0.0); count];
    let mut bends: Vec<Option<Piece>> = vec![None; count];
    let mut bend_count = 0usize;
    for index in 0..count.saturating_sub(1) {
        let (before, after) = (elements[index].clone(), elements[index + 1].clone());
        let (t_in, t_out) = (before.tangent_out()?, after.tangent_in()?);
        let node = before.end();
        let cross = t_in.cross(t_out);
        let cos = t_in.dot(t_out);
        if cross.length() <= 1e-9 && cos > 0.0 {
            continue; // tangent: the pieces abut on a square cut
        }
        let p = node;
        if cos <= -1.0 + 1e-9 {
            return Err(format!(
                "tube: the path doubles back on itself at ({:.4}, {:.4}, {:.4})",
                p.x, p.y, p.z
            ));
        }
        let lines = matches!(before, Element::Line { .. }) && matches!(after, Element::Line { .. });
        if !lines {
            // A corner where an arc meets a line or another arc at an angle.
            // There is no exact mitre here (a cut across the arc is not the
            // line's parallelogram), so the corner is rounded: a bend of the
            // path radius tangent to both elements, which trims them back.
            let degrees = cross.length().atan2(cos).to_degrees();
            if bend <= 0.0 {
                return Err(format!(
                    "tube: the path turns {degrees:.1}° at ({:.4}, {:.4}, {:.4}) where an arc meets it at an angle; a rectangular section cannot mitre an arc, so give a bend radius to round that corner, or make the arc tangent (a tangent constraint or a sketch fillet)",
                    p.x, p.y, p.z
                ));
            }
            let (bend_piece, trimmed_before, trimmed_after) =
                arc_corner_bend(&before, &after, normal, bend, degrees, bend_count)?;
            check_inner_radius(bend, normal.scale(if cross.dot(normal) > 0.0 { 1.0 } else { -1.0 }), normal, section, &format!("bend {bend_count}"))?;
            elements[index] = trimmed_before;
            elements[index + 1] = trimmed_after;
            bends[index] = Some(bend_piece);
            bend_count += 1;
            continue;
        }
        if bend > 0.0 {
            // The tangent arc across the corner, as the round lane lays it.
            let between = (-t_in.dot(t_out)).clamp(-1.0, 1.0).acos(); // angle between the arms
            let setback = bend / (between / 2.0).tan();
            let turn = std::f64::consts::PI - between;
            let axis = cross.normalized()?;
            let entry = node.sub(t_in.scale(setback));
            let inward = axis.cross(t_in).normalized()?;
            let centre = entry.add(inward.scale(bend));
            check_inner_radius(bend, axis, normal, section, &format!("bend {bend_count}"))?;
            trims[index].1 = setback;
            trims[index + 1].0 = setback;
            bends[index] = Some(Piece::Revolved {
                entry,
                tangent: t_in,
                centre,
                axis,
                angle: turn,
                label: format!("BEND{bend_count}"),
            });
            bend_count += 1;
        } else {
            if section.corner > 0.0 {
                return Err(format!(
                    "tube: a sharp mitre (bend radius 0) at ({:.4}, {:.4}, {:.4}) is not built with rounded corners (corner radius {}); give a bend radius or square corners",
                    p.x, p.y, p.z, section.corner
                ));
            }
            let mitre = EndPlane { point: node, normal: t_in.add(t_out).normalized()?, mitre: true };
            tails[index] = Some(mitre);
            heads[index + 1] = Some(mitre);
        }
    }
    let mut out = Vec::with_capacity(count * 2);
    for (index, element) in elements.iter().enumerate() {
        let label = format!("SEG{index}");
        match element {
            Element::Line { start, end } => {
                let span = end.sub(*start);
                let length = span.length();
                let tangent = span.normalized()?;
                let (head_trim, tail_trim) = trims[index];
                if head_trim + tail_trim >= length - 1e-9 * length.max(1.0) {
                    return Err(format!(
                        "tube: a bend radius of {bend} needs {:.6} of the {:.6} long edge at its corners; use a smaller bend radius",
                        head_trim + tail_trim,
                        length
                    ));
                }
                let from = start.add(tangent.scale(head_trim));
                let to = end.sub(tangent.scale(tail_trim));
                let head = heads[index].unwrap_or(EndPlane { point: from, normal: tangent, mitre: false });
                let tail = tails[index].unwrap_or(EndPlane { point: to, normal: tangent, mitre: false });
                check_mitre_fit(from, tangent, normal, head, tail, section, &label)?;
                out.push(Piece::Straight { origin: from, tangent, head, tail, label });
            }
            Element::Arc(arc) => {
                check_inner_radius(arc.radius, arc.axis, normal, section, &format!("the arc of edge {index}"))?;
                out.push(Piece::Revolved {
                    entry: arc.start,
                    tangent: arc.tangent_at(arc.start)?,
                    centre: arc.centre,
                    axis: arc.axis,
                    angle: arc.angle,
                    label,
                });
            }
        }
        if let Some(bend_piece) = bends[index].take() {
            out.push(bend_piece);
        }
    }
    Ok(out)
}

/// A bend of path radius `radius` turning about `axis`: the section's nearest
/// point to the centre must stay off the axis.
/// The bend that rounds a corner where an arc meets a line or another arc at
/// an angle: the circle of the path radius `bend` tangent to both elements on
/// the inside of the turn, as the Revolved piece from the tangent point on
/// `before` to the one on `after`, with both elements trimmed back to them.
/// Refused in plain words when the radius does not fit (an arc too tight for
/// it, or a tangent point past the end of an element).
fn arc_corner_bend(
    before: &Element,
    after: &Element,
    normal: Vec3,
    bend: f64,
    degrees: f64,
    bend_index: usize,
) -> Result<(Piece, Element, Element), String> {
    let node = before.end();
    let (t_in, t_out) = (before.tangent_out()?, after.tangent_in()?);
    let turn = if t_in.cross(t_out).dot(normal) > 0.0 { 1.0 } else { -1.0 };
    let axis = normal.scale(turn);
    let too_big = || {
        format!(
            "tube: a bend radius of {bend} does not fit the {degrees:.1}° corner at ({:.4}, {:.4}, {:.4}) where an arc meets the path at an angle; use a smaller bend radius",
            node.x, node.y, node.z
        )
    };
    // Each element's offset by `bend` toward the inside of the turn.
    enum Offset {
        Line { point: Vec3, direction: Vec3 },
        Circle { centre: Vec3, radius: f64 },
    }
    let offset = |element: &Element, tangent: Vec3| -> Result<Offset, String> {
        let inside = axis.cross(tangent);
        match element {
            Element::Line { .. } => Ok(Offset::Line { point: node.add(inside.scale(bend)), direction: tangent }),
            Element::Arc(arc) => {
                let toward_centre = arc.centre.sub(node).dot(inside) > 0.0;
                let radius = if toward_centre { arc.radius - bend } else { arc.radius + bend };
                if radius <= 1e-9 * arc.radius.max(1.0) {
                    return Err(too_big());
                }
                Ok(Offset::Circle { centre: arc.centre, radius })
            }
        }
    };
    let (first, second) = (offset(before, t_in)?, offset(after, t_out)?);
    // In-plane coordinates about the node.
    let e1 = t_in;
    let e2 = normal.cross(e1);
    let to2 = |v: Vec3| {
        let d = v.sub(node);
        (d.dot(e1), d.dot(e2))
    };
    let to3 = |(x, y): (f64, f64)| node.add(e1.scale(x)).add(e2.scale(y));
    let line_circle = |point: Vec3, direction: Vec3, centre: Vec3, radius: f64| -> Vec<(f64, f64)> {
        let (px, py) = to2(point);
        let (dx, dy) = (direction.dot(e1), direction.dot(e2));
        let (cx, cy) = to2(centre);
        let (fx, fy) = (px - cx, py - cy);
        let b = fx * dx + fy * dy;
        let c = fx * fx + fy * fy - radius * radius;
        let disc = b * b - c;
        if disc < 0.0 {
            return Vec::new();
        }
        let root = disc.sqrt();
        [-b - root, -b + root].iter().map(|t| (px + dx * t, py + dy * t)).collect()
    };
    let candidates: Vec<(f64, f64)> = match (&first, &second) {
        (Offset::Line { point, direction }, Offset::Circle { centre, radius })
        | (Offset::Circle { centre, radius }, Offset::Line { point, direction }) => line_circle(*point, *direction, *centre, *radius),
        (Offset::Circle { centre: c0, radius: r0 }, Offset::Circle { centre: c1, radius: r1 }) => {
            let ((x0, y0), (x1, y1)) = (to2(*c0), to2(*c1));
            let (dx, dy) = (x1 - x0, y1 - y0);
            let d = (dx * dx + dy * dy).sqrt();
            if d <= 1e-12 || d > r0 + r1 || d < (r0 - r1).abs() {
                Vec::new()
            } else {
                let a = (r0 * r0 - r1 * r1 + d * d) / (2.0 * d);
                let h = (r0 * r0 - a * a).max(0.0).sqrt();
                let (mx, my) = (x0 + a * dx / d, y0 + a * dy / d);
                vec![(mx - h * dy / d, my + h * dx / d), (mx + h * dy / d, my - h * dx / d)]
            }
        }
        (Offset::Line { .. }, Offset::Line { .. }) => Vec::new(),
    };
    let centre2 = candidates
        .into_iter()
        .min_by(|a, b| (a.0 * a.0 + a.1 * a.1).total_cmp(&(b.0 * b.0 + b.1 * b.1)))
        .ok_or_else(too_big)?;
    let centre = to3(centre2);
    // The tangent points: the foot on a line, the radial point on an arc.
    let foot = |element: &Element| -> Vec3 {
        match element {
            Element::Line { start, end } => {
                let direction = end.sub(*start).scale(1.0 / end.sub(*start).length());
                start.add(direction.scale(centre.sub(*start).dot(direction)))
            }
            Element::Arc(arc) => {
                let r = centre.sub(arc.centre);
                arc.centre.add(r.scale(arc.radius / r.length()))
            }
        }
    };
    let (p_in, p_out) = (foot(before), foot(after));
    // Trim each element to its tangent point; refuse a point outside it.
    let swept = |arc: &ArcPiece, from: Vec3, to: Vec3| -> f64 {
        let (r0, r1) = (from.sub(arc.centre), to.sub(arc.centre));
        let mut angle = r0.cross(r1).dot(arc.axis).atan2(r0.dot(r1));
        if angle < 0.0 {
            angle += std::f64::consts::TAU;
        }
        angle
    };
    let small = 1e-9;
    let trimmed_before = match before {
        Element::Line { start, end } => {
            let length = end.sub(*start).length();
            let keep = p_in.sub(*start).dot(t_in);
            if keep <= small * length.max(1.0) || keep > length * (1.0 + small) {
                return Err(too_big());
            }
            Element::Line { start: *start, end: p_in }
        }
        Element::Arc(arc) => {
            let angle = swept(arc, arc.start, p_in);
            if angle <= small || angle > arc.angle * (1.0 + small) {
                return Err(too_big());
            }
            Element::Arc(ArcPiece { end: p_in, angle, ..*arc })
        }
    };
    let trimmed_after = match after {
        Element::Line { start, end } => {
            let length = end.sub(*start).length();
            let cut = p_out.sub(*start).dot(t_out);
            if cut < -small * length.max(1.0) || cut >= length * (1.0 - small) {
                return Err(too_big());
            }
            Element::Line { start: p_out, end: *end }
        }
        Element::Arc(arc) => {
            let cut = swept(arc, arc.start, p_out);
            if cut >= arc.angle * (1.0 - small) {
                return Err(too_big());
            }
            Element::Arc(ArcPiece { start: p_out, angle: arc.angle - cut, ..*arc })
        }
    };
    let entry_tangent = trimmed_before.tangent_out()?;
    let bend_arc = ArcPiece { start: p_in, end: p_out, centre, radius: bend, axis, angle: 0.0 };
    let angle = swept(&bend_arc, p_in, p_out);
    if angle <= small {
        return Err(too_big());
    }
    let piece = Piece::Revolved {
        entry: p_in,
        tangent: entry_tangent,
        centre,
        axis,
        angle,
        label: format!("BEND{bend_index}"),
    };
    Ok((piece, trimmed_before, trimmed_after))
}

fn check_inner_radius(radius: f64, axis: Vec3, normal: Vec3, section: &Section, what: &str) -> Result<(), String> {
    let side = if axis.dot(normal) > 0.0 { 1.0 } else { -1.0 };
    let reach = (side * section.a_min).max(side * section.a_max);
    let inner = radius - reach;
    if inner <= 1e-9 * radius.max(1.0) {
        return Err(format!(
            "tube: {what} has a path radius of {radius} but the section reaches {reach} toward its centre, so the inner radius would be {inner}; use a larger bend radius or move the anchor"
        ));
    }
    Ok(())
}

/// Where the section's offset line `a` meets an end plane, as a distance along
/// the path from `origin`.
fn station(origin: Vec3, tangent: Vec3, left: Vec3, a: f64, plane: EndPlane) -> f64 {
    let base = origin.add(left.scale(a));
    plane.point.sub(base).dot(plane.normal) / tangent.dot(plane.normal)
}

/// A mitred straight piece must keep positive length along both of its side
/// lines: a short leg between two mitres can have its inner side used up.
fn check_mitre_fit(
    origin: Vec3,
    tangent: Vec3,
    normal: Vec3,
    head: EndPlane,
    tail: EndPlane,
    section: &Section,
    label: &str,
) -> Result<(), String> {
    if !head.mitre && !tail.mitre {
        return Ok(());
    }
    let left = normal.cross(tangent);
    for a in [section.a_min, section.a_max] {
        let span = station(origin, tangent, left, a, tail) - station(origin, tangent, left, a, head);
        if span <= 1e-9 {
            return Err(format!(
                "tube: the mitres of edge {} leave its side at offset {a} with a length of {span:.6}; the section is too thick for the edge between the corners (lengthen the edge or give a bend radius)",
                label.trim_start_matches("SEG")
            ));
        }
    }
    Ok(())
}

/// The section's boundary at `point` in the plane `(left, normal)`, with each
/// curve's role, going round counter-clockwise from the bottom edge.
fn section_curves(point: Vec3, left: Vec3, normal: Vec3, s: &Section) -> Result<(Vec<NurbsCurve>, Vec<&'static str>), String> {
    let at = |a: f64, b: f64| point.add(left.scale(a)).add(normal.scale(b));
    let r = s.corner;
    if r <= 0.0 {
        return Ok((
            vec![
                make_line(at(s.a_min, s.b_min), at(s.a_max, s.b_min))?,
                make_line(at(s.a_max, s.b_min), at(s.a_max, s.b_max))?,
                make_line(at(s.a_max, s.b_max), at(s.a_min, s.b_max))?,
                make_line(at(s.a_min, s.b_max), at(s.a_min, s.b_min))?,
            ],
            vec!["Bottom", "Left", "Top", "Right"],
        ));
    }
    use std::f64::consts::{FRAC_PI_2, PI};
    Ok((
        vec![
            make_line(at(s.a_min + r, s.b_min), at(s.a_max - r, s.b_min))?,
            make_arc(at(s.a_max - r, s.b_min + r), left, normal, r, -FRAC_PI_2, 0.0)?,
            make_line(at(s.a_max, s.b_min + r), at(s.a_max, s.b_max - r))?,
            make_arc(at(s.a_max - r, s.b_max - r), left, normal, r, 0.0, FRAC_PI_2)?,
            make_line(at(s.a_max - r, s.b_max), at(s.a_min + r, s.b_max))?,
            make_arc(at(s.a_min + r, s.b_max - r), left, normal, r, FRAC_PI_2, PI)?,
            make_line(at(s.a_min, s.b_max - r), at(s.a_min, s.b_min + r))?,
            make_arc(at(s.a_min + r, s.b_min + r), left, normal, r, PI, 1.5 * PI)?,
        ],
        vec!["Bottom", "C0", "Left", "C1", "Top", "C2", "Right", "C3"],
    ))
}

/// One piece as a named solid. End caps carry a [`CAP_MARK`] name with the
/// piece index and `0` (head) or `1` (tail).
fn piece_solid(piece: &Piece, index: usize, normal: Vec3, s: &Section, prefix: &str) -> Result<BrepSolid, String> {
    let cap = |end: u8| format!("{CAP_MARK}{index}:{end}");
    let side = |label: &str, role: &str| side_face_name(prefix, label, role);
    match piece {
        Piece::Straight { origin, tangent, head, tail, label } => {
            let left = normal.cross(*tangent).normalized()?;
            if s.corner <= 0.0 {
                // The in-plane quadrilateral at the bottom, extruded up the normal.
                let corner = |a: f64, plane: EndPlane| {
                    origin.add(left.scale(a)).add(normal.scale(s.b_min)).add(tangent.scale(station(*origin, *tangent, left, a, plane)))
                };
                let (r0, r1) = (corner(s.a_min, *head), corner(s.a_min, *tail));
                let (l0, l1) = (corner(s.a_max, *head), corner(s.a_max, *tail));
                let profile = vec![make_line(r0, r1)?, make_line(r1, l1)?, make_line(l1, l0)?, make_line(l0, r0)?];
                let mut solid = crate::extrude_profile_brep_per_curve(&profile, normal, s.b_max - s.b_min)?;
                let names = [side(label, "Right"), cap(1), side(label, "Left"), cap(0), side(label, "Bottom"), side(label, "Top")];
                super::name_faces(&mut solid, &names);
                Ok(solid)
            } else {
                let start = origin.add(tangent.scale(station(*origin, *tangent, left, 0.0, *head)));
                let length = station(*origin, *tangent, left, 0.0, *tail) - station(*origin, *tangent, left, 0.0, *head);
                let (curves, roles) = section_curves(start, left, normal, s)?;
                let mut solid = crate::extrude_profile_brep_per_curve(&curves, *tangent, length)?;
                let mut names: Vec<String> = roles.iter().map(|role| side(label, role)).collect();
                names.push(cap(0));
                names.push(cap(1));
                super::name_faces(&mut solid, &names);
                Ok(solid)
            }
        }
        Piece::Revolved { entry, tangent, centre, axis, angle, label } => {
            let left = normal.cross(*tangent).normalized()?;
            if s.corner <= 0.0 {
                // Square corners: the in-plane annular sector at the bottom,
                // extruded up the normal, as a square straight is built. Its
                // inner and outer walls are extruded circular arcs (the
                // carrier an Extrude of a sketch arc gets), which display as
                // smooth curves; a partial revolve's general surface of
                // revolution meshed into visible facets (owner 2026-12-07).
                let at = |a: f64| entry.add(left.scale(a)).add(normal.scale(s.b_min));
                let hub = centre.add(normal.scale(s.b_min));
                let wall = |a: f64| -> Result<(NurbsCurve, Vec3), String> {
                    let radial = at(a).sub(hub);
                    let radius = radial.length();
                    let x_axis = radial.normalized()?;
                    let y_axis = axis.cross(x_axis);
                    let end = hub.add(x_axis.scale(radius * angle.cos())).add(y_axis.scale(radius * angle.sin()));
                    Ok((make_arc(hub, x_axis, y_axis, radius, 0.0, *angle)?, end))
                };
                let (right, r1) = wall(s.a_min)?;
                let (left_wall, l1) = wall(s.a_max)?;
                let (r0, l0) = (at(s.a_min), at(s.a_max));
                let profile = vec![right, make_line(r1, l1)?, left_wall.reversed()?, make_line(l0, r0)?];
                let mut solid = crate::extrude_profile_brep_per_curve(&profile, normal, s.b_max - s.b_min)?;
                let names = [side(label, "Right"), cap(1), side(label, "Left"), cap(0), side(label, "Bottom"), side(label, "Top")];
                super::name_faces(&mut solid, &names);
                return Ok(solid);
            }
            let (curves, roles) = section_curves(*entry, left, normal, s)?;
            let side_names: Vec<Option<String>> = roles.iter().map(|role| Some(side(label, role))).collect();
            revolve_profile_brep_named_seamed(&curves, *centre, *axis, *angle, &side_names, &[Some(cap(0)), Some(cap(1))])
        }
    }
}

/// The whole run as ONE solid: pieces built, interior caps dropped, rims sewn.
fn sewn_run(pieces: &[Piece], normal: Vec3, s: &Section, prefix: &str) -> Result<BrepSolid, String> {
    let solids: Vec<BrepSolid> = pieces
        .iter()
        .enumerate()
        .map(|(index, piece)| piece_solid(piece, index, normal, s, prefix))
        .collect::<Result<_, _>>()?;
    let last = solids.len() - 1;
    let head_cap = format!("{CAP_MARK}0:0");
    let tail_cap = format!("{CAP_MARK}{last}:1");
    let rename = |solid: &mut BrepSolid| {
        for face in solid.shells.iter_mut().flat_map(|shell| shell.faces.iter_mut()) {
            match face.name.as_deref() {
                Some(n) if n == head_cap => face.name = Some(end_face_name(prefix, false)),
                Some(n) if n == tail_cap => face.name = Some(end_face_name(prefix, true)),
                _ => {}
            }
        }
    };
    if solids.len() == 1 {
        let mut solid = solids.into_iter().next().expect("one piece");
        rename(&mut solid);
        return Ok(solid);
    }
    let interior = |_: &BrepSolid, face: &crate::FaceRecord| -> bool {
        face.name.as_deref().is_some_and(|n| n.starts_with(CAP_MARK) && n != head_cap && n != tail_cap)
    };
    let stitched = super::stitch_faces(&solids, &interior);
    let (mut sewn, report) = sew_solid(&stitched, 1e-7).map_err(|error| format!("tube: sewing the rectangular section's pieces failed: {error}"))?;
    let issues = sewn.validate();
    if report.open_edges_after != 0 || !report.oriented_outward || !issues.is_empty() {
        return Err(format!(
            "tube: the rectangular section's {} pieces did not close into a solid ({} open edges, {} topology issues)",
            solids.len(),
            report.open_edges_after,
            issues.len()
        ));
    }
    rename(&mut sewn);
    Ok(sewn)
}

