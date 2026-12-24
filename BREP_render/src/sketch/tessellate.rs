//! Tessellate solved sketch geometry into world-space overlay lines and points.
//!
//! Curves are sampled in the sketch plane; construction geometry uses dashed
//! polylines. Colors come from solver mobility and interaction state, with
//! selection taking precedence over hover. Overlay colors use normalized sRGB.

use std::f64::consts::PI;

use serde_json::Value;

use super::doc::{id_key, point_index, SketchDiagnostics, SketchDoc, SketchGeometry, SketchPoint};
use super::PlaneFrame;
use crate::color::hex_to_srgb_f32 as rgb;
use crate::style::SketchColors;

/// Circle/bezier-span segment count (the previous overlay's 64-gon).
const CIRCLE_SEGMENTS: usize = 64;

/// The `set_overlay` group names (byte-identical to the previous sketcher's).
pub const OVERLAY_GEOMETRY: &str = "sketch-geometry";
pub const OVERLAY_POINTS: &str = "sketch-points";
/// The in-progress draw-tool rubber-band preview group (S3a).
pub const OVERLAY_PREVIEW: &str = "sketch-preview";

/// Screen-constant point size in CSS px (the previous `pointSizePx` default). The
/// sketch pick/highlight radius is derived from this (see
/// `EngineState::sketch_pick_radius`) so the two track one number.
pub(crate) const POINT_SIZE_PX: f32 = 8.0;

/// Flat overlay buffers ready for the `set_overlay` channel: `line_*` hold
/// consecutive segment endpoints (xyz per vertex / rgb per vertex), `point_*` hold
/// one billboarded point per vertex.
#[derive(Clone, Debug, Default)]
pub struct SketchTessellation {
    pub line_positions: Vec<f32>,
    pub line_colors: Vec<f32>,
    pub point_positions: Vec<f32>,
    pub point_colors: Vec<f32>,
    /// Unshaded triangles drawn UNDER every overlay line and point: the
    /// background-coloured casing of reference curves (3 vertices per triangle).
    pub tri_positions: Vec<f32>,
    pub tri_colors: Vec<f32>,
}

impl SketchTessellation {
    /// Number of line SEGMENTS (2 vertices = 6 position floats each).
    pub fn line_segment_count(&self) -> usize {
        self.line_positions.len() / 6
    }

    /// Number of overlay POINTS (3 position floats each).
    pub fn point_count(&self) -> usize {
        self.point_positions.len() / 3
    }
}

/// Tessellate without interaction coloring. `world_per_pixel` sizes construction dashes.
pub fn tessellate(
    doc: &SketchDoc,
    diag: &SketchDiagnostics,
    plane: &PlaneFrame,
    world_per_pixel: f64,
    colors: &SketchColors,
) -> SketchTessellation {
    tessellate_with_state(doc, diag, plane, world_per_pixel, colors, None, &[])
}

/// Tessellate a solved sketch, coloring the hovered + selected entities distinctly:
/// a selected entity paints `colors.selected` (amber), a hovered
/// one `colors.hovered` (light blue); selection beats hover, and both override the
/// mobility color. Every color comes from `colors` (a [`SketchColors`] view of the
/// display settings). `hovered` / `selection` are entity refs
/// (`{"kind":"point"|"geometry","id":<id>}`); an empty hover + selection reproduce
/// the read-only [`tessellate`] output byte-for-byte.
pub fn tessellate_with_state(
    doc: &SketchDoc,
    diag: &SketchDiagnostics,
    plane: &PlaneFrame,
    world_per_pixel: f64,
    colors: &SketchColors,
    hovered: Option<&Value>,
    selection: &[Value],
) -> SketchTessellation {
    tessellate_with_marks(doc, diag, plane, world_per_pixel, colors, hovered, selection, &std::collections::HashSet::new())
}

/// [`tessellate_with_state`], drawing the reference curves whose geometry id is
/// in `broken` (a linked edge whose source is gone) in the conflict colour with
/// a short broken dash and no link mark, so a broken link reads apart from a
/// live one without relying on colour alone.
#[allow(clippy::too_many_arguments)]
pub fn tessellate_with_marks(
    doc: &SketchDoc,
    diag: &SketchDiagnostics,
    plane: &PlaneFrame,
    world_per_pixel: f64,
    colors: &SketchColors,
    hovered: Option<&Value>,
    selection: &[Value],
    broken: &std::collections::HashSet<String>,
) -> SketchTessellation {
    let mut out = SketchTessellation::default();

    let by_id = point_index(doc);
    let get = |id: &serde_json::Value| by_id.get(&id_key(id)).copied();

    let dash_len = (8.0 * world_per_pixel).max(0.02);
    let gap_len = (6.0 * world_per_pixel).max(0.01);

    let expanded = doc.geometries.iter().any(|g| g.geom_type == "text").then(|| super::text::expanded(doc).ok()).flatten();
    if let Some(derived) = &expanded {
        for geo in derived.geometries.iter().filter(|g| g.extra.contains_key("textOwner")) {
            let poly = geometry_polyline_uv(geo, derived);
            let world: Vec<_> = poly.iter().map(|p| plane.to_world(p[0], p[1])).collect();
            let color = interaction_color(colors, colors.geometry, hovered, selection, "geometry", &geo.extra["textOwner"]);
            push_solid(&mut out, &world, rgb(color));
        }
    }

    // --- curves -> overlay line segments --------------------------------------
    for geo in &doc.geometries {
        let pts = match sample_geometry(geo, &get, plane) {
            Some(pts) if pts.len() >= 2 => pts,
            _ => continue,
        };
        let mobility = match diag.geometry_movable(&geo.id) {
            None => colors.geometry,
            Some(true) => colors.movable,
            Some(false) => colors.locked,
        };
        // A REFERENCE curve (a linked model edge) has its own colour, a dash-dot
        // line and a link mark, so it never reads as construction (owner 2026-12-09).
        if doc.is_reference_geometry(geo) {
            let is_broken = broken.contains(&id_key(&geo.id));
            let base = if is_broken { colors.conflict } else { colors.reference };
            let color = interaction_color(colors, base, hovered, selection, "geometry", &geo.id);
            let rgb = rgb(color);
            let px = world_per_pixel.max(1e-9);
            if is_broken {
                // BROKEN (its source edge is gone): cased like a live reference, but
                // in the conflict colour, dashed short and even, with no link mark —
                // the link is what is missing.
                push_casing(&mut out, &pts, plane, CASING_HALF_PX * px, rgb_of(colors.background));
                push_pattern(&mut out, &pts, rgb, &[(true, 4.0 * px), (false, 4.0 * px)]);
                continue;
            }
            // A continuous casing in the viewport background colour sits under the
            // dash-dot so it reads on a light face as on the background (master
            // 2026-12-09: violet is 1.9:1 on the face fill, the casing 12:1). It is
            // triangles, drawn before every line and point, so a profile edge of the
            // user's own on the reference or a point on it is never hidden by it.
            let rings = link_mark_rings(&pts, plane, px);
            let bg = rgb_of(colors.background);
            push_casing(&mut out, &pts, plane, CASING_HALF_PX * px, bg);
            for ring in &rings {
                push_casing(&mut out, ring, plane, CASING_HALF_PX * px, bg);
            }
            push_pattern(&mut out, &pts, rgb, &[(true, 12.0 * px), (false, 4.0 * px), (true, 2.0 * px), (false, 4.0 * px)]);
            for ring in &rings {
                push_solid(&mut out, ring, rgb);
            }
            continue;
        }
        let color = interaction_color(colors, mobility, hovered, selection, "geometry", &geo.id);
        let rgb = rgb(color);
        if geo.construction() {
            push_dashed(&mut out, &pts, rgb, dash_len, gap_len);
        } else {
            push_solid(&mut out, &pts, rgb);
        }
    }

    // --- points -> billboarded overlay points ---------------------------------
    let constrained = doc.constrained_point_keys();
    for p in &doc.points {
        let mobility = diag.point_movable(&p.id);
        let base = if p.external_reference {
            // References (origin, linked points) never move: always their colour.
            colors.reference
        } else if p.construction {
            // A construction point keeps its own colour while it can move, and turns
            // the locked colour once fully constrained, as construction lines do.
            if mobility == Some(false) {
                colors.locked
            } else {
                colors.construction_point
            }
        } else if let Some(movable) = mobility {
            if movable {
                colors.movable
            } else {
                colors.locked
            }
        } else {
            // No solver mobility (shouldn't happen for a solved sketch): fall back
            // to the default heuristic — a free, unconstrained, unpinned point reads as
            // under-constrained.
            let under = !doc.is_grounded(&p.id) && !constrained.contains(&id_key(&p.id));
            if under {
                colors.under_constrained_point
            } else {
                colors.point
            }
        };
        let color = interaction_color(colors, base, hovered, selection, "point", &p.id);
        let w = plane.to_world(p.x, p.y);
        out.point_positions
            .extend_from_slice(&[w[0] as f32, w[1] as f32, w[2] as f32]);
        let c = rgb(color);
        out.point_colors.extend_from_slice(&c);
    }

    out
}

/// Resolve the final draw color for an entity: selection (`colors.selected`, amber)
/// beats hover (`colors.hovered`, light blue), and either overrides the passed-in
/// `base` mobility color. `pub(crate)` so the constraint-annotation overlays (glyphs +
/// dim leaders) emphasize a selected / hovered constraint with the SAME amber /
/// light-blue as points + geometry.
pub(crate) fn interaction_color(
    colors: &SketchColors,
    base: u32,
    hovered: Option<&Value>,
    selection: &[Value],
    kind: &str,
    id: &Value,
) -> u32 {
    if selection.iter().any(|r| ref_matches(r, kind, id)) {
        colors.selected
    } else if hovered.map_or(false, |r| ref_matches(r, kind, id)) {
        colors.hovered
    } else {
        base
    }
}

/// Whether an entity ref (`{"kind":…,"id":…}`) names the `(kind, id)` entity —
/// ids compared via [`id_key`] so a numeric `4` and string `"4"` match the solver's
/// identity keying. `pub(crate)` so the constraint overlays share the one matcher.
///
/// An ARRAY of refs matches when any of them does: a box drag's live preview
/// lights its whole take through the one hover slot.
pub(crate) fn ref_matches(r: &Value, kind: &str, id: &Value) -> bool {
    if let Value::Array(refs) = r {
        return refs.iter().any(|r| ref_matches(r, kind, id));
    }
    r.get("kind").and_then(Value::as_str) == Some(kind)
        && r.get("id").map(id_key) == Some(id_key(id))
}

/// Build the `set_overlay` JSON (`{groups:[…]}`) for a solved sketch — two named
/// groups (`sketch-geometry` lines, `sketch-points` points) fed as-is to
/// `EngineState::set_overlay_json`.
pub fn overlay_json(
    doc: &SketchDoc,
    diag: &SketchDiagnostics,
    plane: &PlaneFrame,
    world_per_pixel: f64,
    colors: &SketchColors,
) -> String {
    overlay_json_with_state(doc, diag, plane, world_per_pixel, colors, None, &[])
}

/// Like [`overlay_json`], but colors the hovered + selected entities (S2).
pub fn overlay_json_with_state(
    doc: &SketchDoc,
    diag: &SketchDiagnostics,
    plane: &PlaneFrame,
    world_per_pixel: f64,
    colors: &SketchColors,
    hovered: Option<&Value>,
    selection: &[Value],
) -> String {
    overlay_json_with_marks(doc, diag, plane, world_per_pixel, colors, hovered, selection, &std::collections::HashSet::new())
}

/// [`overlay_json_with_state`] with the broken references marked (see
/// [`tessellate_with_marks`]).
#[allow(clippy::too_many_arguments)]
pub fn overlay_json_with_marks(
    doc: &SketchDoc,
    diag: &SketchDiagnostics,
    plane: &PlaneFrame,
    world_per_pixel: f64,
    colors: &SketchColors,
    hovered: Option<&Value>,
    selection: &[Value],
    broken: &std::collections::HashSet<String>,
) -> String {
    let tess = tessellate_with_marks(doc, diag, plane, world_per_pixel, colors, hovered, selection, broken);
    serde_json::json!({
        "groups": [
            {
                "name": OVERLAY_GEOMETRY,
                "renderOrder": 10000,
                // A zero normal draws a triangle unshaded (shaders.wgsl `fs_overlay_tri`).
                "tris": { "positions": tess.tri_positions, "colors": tess.tri_colors, "normals": vec![0.0f32; tess.tri_positions.len()] },
                "lines": { "positions": tess.line_positions, "colors": tess.line_colors },
            },
            {
                "name": OVERLAY_POINTS,
                "renderOrder": 10001,
                "points": {
                    "positions": tess.point_positions,
                    "colors": tess.point_colors,
                    "size": POINT_SIZE_PX,
                },
            },
        ]
    })
    .to_string()
}

/// Sample one geometry into an ordered world-space polyline, or `None` if a
/// referenced point is missing or the geometry is degenerate. Mirrors the previous
/// per-type overlay sampling. The in-plane sampling lives in
/// [`sample_geometry_uv`]; this just embeds it in world space via the plane.
fn sample_geometry<'a>(
    geo: &SketchGeometry,
    get: &impl Fn(&serde_json::Value) -> Option<&'a SketchPoint>,
    plane: &PlaneFrame,
) -> Option<Vec<[f64; 3]>> {
    let uv = sample_geometry_uv(geo, get)?;
    Some(uv.into_iter().map(|[u, v]| plane.to_world(u, v)).collect())
}

/// Sample one geometry into an ordered in-plane `(u, v)` polyline (the same
/// per-type sampling [`sample_geometry`] embeds in world space), or `None` if a
/// referenced point is missing or the geometry is degenerate. This is the polyline
/// the S2 hit-test measures point-to-segment distance against.
fn sample_geometry_uv<'a>(
    geo: &SketchGeometry,
    get: &impl Fn(&serde_json::Value) -> Option<&'a SketchPoint>,
) -> Option<Vec<[f64; 2]>> {
    let ids = &geo.points;
    match geo.geom_type.as_str() {
        "line" if ids.len() >= 2 => {
            let p0 = get(&ids[0])?;
            let p1 = get(&ids[1])?;
            Some(vec![[p0.x, p0.y], [p1.x, p1.y]])
        }
        "circle" if ids.len() >= 2 => {
            let pc = get(&ids[0])?;
            let pr = get(&ids[1])?;
            let r = (pr.x - pc.x).hypot(pr.y - pc.y);
            if !r.is_finite() || r < 1e-9 {
                return None;
            }
            let mut pts = Vec::with_capacity(CIRCLE_SEGMENTS + 1);
            for i in 0..=CIRCLE_SEGMENTS {
                let t = (i as f64 / CIRCLE_SEGMENTS as f64) * 2.0 * PI;
                pts.push([pc.x + r * t.cos(), pc.y + r * t.sin()]);
            }
            Some(pts)
        }
        "arc" if ids.len() >= 3 => {
            let pc = get(&ids[0])?;
            let pa = get(&ids[1])?;
            let pb = get(&ids[2])?;
            let r = (pa.x - pc.x).hypot(pa.y - pc.y);
            if !r.is_finite() || r < 1e-9 {
                return None;
            }
            let a0 = (pa.y - pc.y).atan2(pa.x - pc.x);
            let a1 = (pb.y - pc.y).atan2(pb.x - pc.x);
            let mut d = a1 - a0;
            d = d.rem_euclid(2.0 * PI);
            if d.abs() < 1e-6 {
                d = 2.0 * PI;
            }
            let segs = (((CIRCLE_SEGMENTS as f64) * d / (2.0 * PI)).ceil() as usize).max(8);
            let mut pts = Vec::with_capacity(segs + 1);
            for i in 0..=segs {
                let t = a0 + d * (i as f64 / segs as f64);
                pts.push([pc.x + r * t.cos(), pc.y + r * t.sin()]);
            }
            Some(pts)
        }
        "ellipse" if ids.len() >= 3 => {
            // Affine image of the unit circle: c + cos(t)·(maj-c) + sin(t)·(min-c).
            let pc = get(&ids[0])?;
            let pmaj = get(&ids[1])?;
            let pmin = get(&ids[2])?;
            let (ex, ey) = (pmaj.x - pc.x, pmaj.y - pc.y);
            let (fx, fy) = (pmin.x - pc.x, pmin.y - pc.y);
            let mut pts = Vec::with_capacity(CIRCLE_SEGMENTS + 1);
            for i in 0..=CIRCLE_SEGMENTS {
                let t = (i as f64 / CIRCLE_SEGMENTS as f64) * 2.0 * PI;
                let (c, s) = (t.cos(), t.sin());
                pts.push([pc.x + c * ex + s * fx, pc.y + c * ey + s * fy]);
            }
            Some(pts)
        }
        "ellipseArc" if ids.len() >= 5 => {
            // The kernel's reading: û toward the major end, the minor half-axis
            // the projection of the minor end on v̂ ⟂ û; counter-clockwise in
            // the ellipse's own parameter from start to end.
            let [pc, pmaj, pmin, ps, pe] = [0, 1, 2, 3, 4].map(|k| get(&ids[k]));
            let (pc, pmaj, pmin, ps, pe) = (pc?, pmaj?, pmin?, ps?, pe?);
            let (ex, ey) = (pmaj.x - pc.x, pmaj.y - pc.y);
            let a = ex.hypot(ey);
            if !a.is_finite() || a < 1e-9 {
                return None;
            }
            let (px, py) = (-ey / a, ex / a);
            let b = ((pmin.x - pc.x) * px + (pmin.y - pc.y) * py).abs();
            if !b.is_finite() || b < 1e-9 {
                return None;
            }
            let (fx, fy) = (b * px, b * py);
            let det = ex * fy - ey * fx;
            let theta = |p: &SketchPoint| {
                let (dx, dy) = (p.x - pc.x, p.y - pc.y);
                ((ex * dy - ey * dx) / det).atan2((dx * fy - dy * fx) / det)
            };
            let t0 = theta(ps);
            let sweep = (theta(pe) - t0).rem_euclid(2.0 * PI);
            if sweep < 1e-9 {
                return None;
            }
            let segs = (((CIRCLE_SEGMENTS as f64) * sweep / (2.0 * PI)).ceil() as usize).max(8);
            Some(
                (0..=segs)
                    .map(|i| {
                        let t = t0 + sweep * (i as f64 / segs as f64);
                        let (c, s) = (t.cos(), t.sin());
                        [pc.x + c * ex + s * fx, pc.y + c * ey + s * fy]
                    })
                    .collect(),
            )
        }
        "bezier" if ids.len() >= 4 => {
            let seg_count = (ids.len() - 1) / 3;
            if seg_count < 1 {
                return None;
            }
            let mut pts = Vec::new();
            for seg in 0..seg_count {
                let i0 = seg * 3;
                let p0 = get(&ids[i0])?;
                let p1 = get(&ids[i0 + 1])?;
                let p2 = get(&ids[i0 + 2])?;
                let p3 = get(&ids[i0 + 3])?;
                for i in 0..=CIRCLE_SEGMENTS {
                    if seg > 0 && i == 0 {
                        continue; // avoid duplicating the shared knot
                    }
                    let t = i as f64 / CIRCLE_SEGMENTS as f64;
                    let mt = 1.0 - t;
                    let bx = mt * mt * mt * p0.x
                        + 3.0 * mt * mt * t * p1.x
                        + 3.0 * mt * t * t * p2.x
                        + t * t * t * p3.x;
                    let by = mt * mt * mt * p0.y
                        + 3.0 * mt * mt * t * p1.y
                        + 3.0 * mt * t * t * p2.y
                        + t * t * t * p3.y;
                    pts.push([bx, by]);
                }
            }
            Some(pts)
        }
        _ => None,
    }
}

/// The in-plane `(u, v)` polyline for one geometry, resolving its point ids against
/// `doc` (the public entry the S2 hit-test uses). Empty when a referenced point is
/// missing or the geometry is degenerate/unknown.
pub fn geometry_polyline_uv(geom: &SketchGeometry, doc: &SketchDoc) -> Vec<[f64; 2]> {
    let by_id = point_index(doc);
    let get = |id: &serde_json::Value| by_id.get(&id_key(id)).copied();
    sample_geometry_uv(geom, &get).unwrap_or_default()
}

/// Push a solid polyline as consecutive line segments (per-vertex color).
fn push_solid(out: &mut SketchTessellation, pts: &[[f64; 3]], rgb: [f32; 3]) {
    for pair in pts.windows(2) {
        push_seg(out, pair[0], pair[1], rgb);
    }
}

/// Push a dashed polyline by walking its cumulative arc length (a port of the previous
/// overlay's dashed-polyline builder).
/// Stroke `pts` with a repeating on/off `pattern` of world lengths (a reference's
/// dash-dot: long dash, gap, dot, gap).
pub(crate) fn push_pattern(out: &mut SketchTessellation, pts: &[[f64; 3]], rgb: [f32; 3], pattern: &[(bool, f64)]) {
    if pattern.is_empty() || pattern.iter().any(|(_, len)| !(*len > 0.0)) {
        push_solid(out, pts, rgb);
        return;
    }
    let mut slot = 0usize;
    let mut need = pattern[0].1;
    for pair in pts.windows(2) {
        let mut a = pair[0];
        let b = pair[1];
        let mut seg_len = ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
        if !(seg_len > 1e-12) {
            continue;
        }
        let d = [(b[0] - a[0]) / seg_len, (b[1] - a[1]) / seg_len, (b[2] - a[2]) / seg_len];
        while seg_len > 1e-9 {
            let step = need.min(seg_len);
            let n = [a[0] + d[0] * step, a[1] + d[1] * step, a[2] + d[2] * step];
            if pattern[slot].0 {
                push_seg(out, a, n, rgb);
            }
            a = n;
            seg_len -= step;
            need -= step;
            if need <= 1e-9 {
                slot = (slot + 1) % pattern.len();
                need = pattern[slot].1;
            }
        }
    }
}

/// Half the width of a reference curve's casing, in egui points (the overlay line
/// itself is 2.5 points wide, so the casing shows 1 point each side of it).
pub(crate) const CASING_HALF_PX: f64 = 2.25;

fn rgb_of(c: u32) -> [f32; 3] {
    [((c >> 16) & 0xff) as f32 / 255.0, ((c >> 8) & 0xff) as f32 / 255.0, (c & 0xff) as f32 / 255.0]
}

/// The sketch plane's unit normal in world space.
fn plane_normal(plane: &PlaneFrame) -> [f64; 3] {
    let o = plane.to_world(0.0, 0.0);
    let (ax, ay) = (plane.to_world(1.0, 0.0), plane.to_world(0.0, 1.0));
    let ex = [ax[0] - o[0], ax[1] - o[1], ax[2] - o[2]];
    let ey = [ay[0] - o[0], ay[1] - o[1], ay[2] - o[2]];
    let n = [ex[1] * ey[2] - ex[2] * ey[1], ex[2] * ey[0] - ex[0] * ey[2], ex[0] * ey[1] - ex[1] * ey[0]];
    let l = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt().max(1e-300);
    [n[0] / l, n[1] / l, n[2] / l]
}

/// A band `2 * half` wide along `pts`, in the sketch plane, as triangles: one quad
/// per segment, each lengthened by `half` at both ends so the bends of a curve
/// leave no notch.
fn push_casing(out: &mut SketchTessellation, pts: &[[f64; 3]], plane: &PlaneFrame, half: f64, rgb: [f32; 3]) {
    let n = plane_normal(plane);
    for w in pts.windows(2) {
        let (a, b) = (w[0], w[1]);
        let d = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let l = (d[0] * d[0] + d[1] * d[1] + d[2] * d[2]).sqrt();
        if !(l > 1e-12) {
            continue;
        }
        let d = [d[0] / l, d[1] / l, d[2] / l];
        let s = [n[1] * d[2] - n[2] * d[1], n[2] * d[0] - n[0] * d[2], n[0] * d[1] - n[1] * d[0]];
        let corner = |p: [f64; 3], along: f64, side: f64| {
            [
                p[0] + d[0] * along + s[0] * side,
                p[1] + d[1] * along + s[1] * side,
                p[2] + d[2] * along + s[2] * side,
            ]
        };
        let (a0, a1) = (corner(a, -half, -half), corner(a, -half, half));
        let (b0, b1) = (corner(b, half, -half), corner(b, half, half));
        for p in [a0, b0, b1, a0, b1, a1] {
            out.tri_positions.extend(p.iter().map(|v| *v as f32));
            out.tri_colors.extend_from_slice(&rgb);
        }
    }
}

/// A small chain-link mark at the arc-length middle of a reference curve: two
/// interlocking loops along the curve, about 14 px long, so a linked edge is
/// told apart without relying on colour. Returns the two closed loops (none on a
/// curve too short to carry one).
fn link_mark_rings(pts: &[[f64; 3]], plane: &PlaneFrame, px: f64) -> Vec<Vec<[f64; 3]>> {
    let len = |a: &[f64; 3], b: &[f64; 3]| ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2) + (b[2] - a[2]).powi(2)).sqrt();
    let total: f64 = pts.windows(2).map(|w| len(&w[0], &w[1])).sum();
    if !(total > 20.0 * px) {
        return Vec::new();
    }
    let mut left = total / 2.0;
    let (mut mid, mut dir) = (pts[0], [0.0; 3]);
    for w in pts.windows(2) {
        let l = len(&w[0], &w[1]);
        if l <= 1e-12 {
            continue;
        }
        if left <= l {
            let t = left / l;
            mid = [w[0][0] + (w[1][0] - w[0][0]) * t, w[0][1] + (w[1][1] - w[0][1]) * t, w[0][2] + (w[1][2] - w[0][2]) * t];
            dir = [(w[1][0] - w[0][0]) / l, (w[1][1] - w[0][1]) / l, (w[1][2] - w[0][2]) / l];
            break;
        }
        left -= l;
    }
    // The in-plane normal: the plane's own axes give it without a cross product.
    let o = plane.to_world(0.0, 0.0);
    let (ax, ay) = (plane.to_world(1.0, 0.0), plane.to_world(0.0, 1.0));
    let ex = [ax[0] - o[0], ax[1] - o[1], ax[2] - o[2]];
    let ey = [ay[0] - o[0], ay[1] - o[1], ay[2] - o[2]];
    let (du, dv) = (dir[0] * ex[0] + dir[1] * ex[1] + dir[2] * ex[2], dir[0] * ey[0] + dir[1] * ey[1] + dir[2] * ey[2]);
    let nrm = [-dv * ex[0] + du * ey[0], -dv * ex[1] + du * ey[1], -dv * ex[2] + du * ey[2]];
    let at = |s: f64, t: f64| [mid[0] + dir[0] * s + nrm[0] * t, mid[1] + dir[1] * s + nrm[1] * t, mid[2] + dir[2] * s + nrm[2] * t];
    // Each loop: an elongated octagon 8 px long, 4 px wide, centred ±2.5 px along.
    [-2.5 * px, 2.5 * px]
        .into_iter()
        .map(|centre| {
            (0..=8)
                .map(|k| {
                    let a = std::f64::consts::TAU * (k as f64) / 8.0;
                    at(centre + 4.0 * px * a.cos(), 2.0 * px * a.sin())
                })
                .collect()
        })
        .collect()
}

fn push_dashed(out: &mut SketchTessellation, pts: &[[f64; 3]], rgb: [f32; 3], dl: f64, gl: f64) {
    let mut on = true;
    let mut need = dl;
    for pair in pts.windows(2) {
        let (mut ax, mut ay, mut az) = (pair[0][0], pair[0][1], pair[0][2]);
        let (bx, by, bz) = (pair[1][0], pair[1][1], pair[1][2]);
        let mut seg_len = ((bx - ax).powi(2) + (by - ay).powi(2) + (bz - az).powi(2)).sqrt();
        if !(seg_len > 1e-12) {
            continue;
        }
        let (dx, dy, dz) = (
            (bx - ax) / seg_len,
            (by - ay) / seg_len,
            (bz - az) / seg_len,
        );
        while seg_len > 1e-9 {
            let step = need.min(seg_len);
            let (nx, ny, nz) = (ax + dx * step, ay + dy * step, az + dz * step);
            if on {
                push_seg(out, [ax, ay, az], [nx, ny, nz], rgb);
            }
            ax = nx;
            ay = ny;
            az = nz;
            seg_len -= step;
            need -= step;
            if need <= 1e-9 {
                on = !on;
                need = if on { dl } else { gl };
            }
        }
    }
}

fn push_seg(out: &mut SketchTessellation, a: [f64; 3], b: [f64; 3], rgb: [f32; 3]) {
    out.line_positions.extend_from_slice(&[
        a[0] as f32,
        a[1] as f32,
        a[2] as f32,
        b[0] as f32,
        b[1] as f32,
        b[2] as f32,
    ]);
    out.line_colors
        .extend_from_slice(&[rgb[0], rgb[1], rgb[2], rgb[0], rgb[1], rgb[2]]);
}

// ---------------------------------------------------------------------------
// S3a: draw-tool rubber-band preview.
//
// A separate `sketch-preview` overlay group carrying a dim, dashed polyline of the
// geometry the active tool is about to place — derived from the tool, the pending
// anchor points (in uv), and the current hovered uv. The group is ALWAYS emitted
// (empty when there is nothing to preview) so a stale rubber-band is cleared on the
// next refresh.
// ---------------------------------------------------------------------------

/// Build the `set_overlay` JSON (`{groups:[{name:"sketch-preview", …}]}`) for the
/// in-progress draw-tool geometry. `pending_uv` are the already-placed anchor
/// points (in plane uv), `hover_uv` the live cursor position; `stroke_uv` is the raw
/// freehand handdraw stroke being captured (S6b-3), rendered as a dim solid polyline.
/// `None`/empty inputs emit an empty (clearing) group.
pub fn preview_overlay_json(
    tool: Option<&str>,
    pending_uv: &[[f64; 2]],
    hover_uv: Option<(f64, f64)>,
    stroke_uv: &[[f64; 2]],
    plane: &PlaneFrame,
    world_per_pixel: f64,
    colors: &SketchColors,
) -> String {
    let mut out = SketchTessellation::default();
    let preview = rgb(colors.preview);
    // The live handdraw stroke: a dim SOLID polyline through the raw uv samples.
    if stroke_uv.len() >= 2 {
        let world: Vec<[f64; 3]> = stroke_uv
            .iter()
            .map(|&[u, v]| plane.to_world(u, v))
            .collect();
        for pair in world.windows(2) {
            push_seg(&mut out, pair[0], pair[1], preview);
        }
    }
    if let (Some(tool), Some((hu, hv))) = (tool, hover_uv) {
        let poly = preview_polyline_uv(tool, pending_uv, [hu, hv]);
        if poly.len() >= 2 {
            let world: Vec<[f64; 3]> = poly.iter().map(|&[u, v]| plane.to_world(u, v)).collect();
            let dash = (8.0 * world_per_pixel).max(0.02);
            let gap = (6.0 * world_per_pixel).max(0.01);
            push_dashed(&mut out, &world, preview, dash, gap);
        }
    }
    serde_json::json!({
        "groups": [
            {
                "name": OVERLAY_PREVIEW,
                "renderOrder": 10002,
                "lines": { "positions": out.line_positions, "colors": out.line_colors },
            }
        ]
    })
    .to_string()
}

/// The in-plane preview polyline for the active tool given its pending anchors + the
/// cursor. Empty when there is nothing to preview yet (e.g. `point`, or a tool with
/// no anchor placed).
fn preview_polyline_uv(tool: &str, pending: &[[f64; 2]], cursor: [f64; 2]) -> Vec<[f64; 2]> {
    match tool {
        // Chain segment from the last placed point to the cursor.
        "line" if !pending.is_empty() => vec![*pending.last().unwrap(), cursor],
        // Bezier: the CONTROL POLYGON — a guide polyline through the placed control
        // points and on to the cursor (the geom itself commits on the 4th click, so
        // the partial cubic is never previewed).
        "bezier" if !pending.is_empty() => {
            let mut poly: Vec<[f64; 2]> = pending.to_vec();
            poly.push(cursor);
            poly
        }
        // Axis-aligned (in uv) rectangle from corner A to the cursor (corner B).
        "rect" | "text" if !pending.is_empty() => {
            let [ax, ay] = pending[0];
            let [bx, by] = cursor;
            vec![[ax, ay], [bx, ay], [bx, by], [ax, by], [ax, ay]]
        }
        // Circle centered on the first click, radius = |cursor - center|.
        "circle" if !pending.is_empty() => {
            let [cx, cy] = pending[0];
            let r = (cursor[0] - cx).hypot(cursor[1] - cy);
            if r < 1e-9 {
                Vec::new()
            } else {
                circle_poly(cx, cy, r)
            }
        }
        // Only the center placed → preview the radius line to the cursor.
        "arc" if pending.len() == 1 => vec![pending[0], cursor],
        // Center + start placed → preview the CCW arc start→cursor.
        "arc" if pending.len() >= 2 => {
            let [cx, cy] = pending[0];
            let [sx, sy] = pending[1];
            let r = (sx - cx).hypot(sy - cy);
            if r < 1e-9 {
                Vec::new()
            } else {
                arc_poly(cx, cy, sx, sy, cursor[0], cursor[1], r)
            }
        }
        _ => Vec::new(),
    }
}

/// A closed 64-gon approximation of a circle (uv), matching the overlay renderer.
fn circle_poly(cx: f64, cy: f64, r: f64) -> Vec<[f64; 2]> {
    (0..=CIRCLE_SEGMENTS)
        .map(|i| {
            let t = (i as f64 / CIRCLE_SEGMENTS as f64) * 2.0 * PI;
            [cx + r * t.cos(), cy + r * t.sin()]
        })
        .collect()
}

/// A CCW arc polyline (uv) from `start` to `end` about `center` at radius `r`,
/// matching the overlay renderer's proportional segmentation.
fn arc_poly(cx: f64, cy: f64, sx: f64, sy: f64, ex: f64, ey: f64, r: f64) -> Vec<[f64; 2]> {
    let a0 = (sy - cy).atan2(sx - cx);
    let a1 = (ey - cy).atan2(ex - cx);
    let mut d = (a1 - a0).rem_euclid(2.0 * PI);
    if d.abs() < 1e-6 {
        d = 2.0 * PI;
    }
    let segs = (((CIRCLE_SEGMENTS as f64) * d / (2.0 * PI)).ceil() as usize).max(8);
    (0..=segs)
        .map(|i| {
            let t = a0 + d * (i as f64 / segs as f64);
            [cx + r * t.cos(), cy + r * t.sin()]
        })
        .collect()
}
