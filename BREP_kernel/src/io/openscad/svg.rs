//! An SVG drawing read for `import()`: the filled outlines of its shapes,
//! exactly (lines, circular and elliptical arcs and cubic Béziers, a
//! quadratic raised to the cubic it is), in the program's millimetres, read
//! as OpenSCAD reads them.
//!
//! Written from the public SVG 1.1 specification (coordinate systems and
//! `viewBox`, transforms, basic shapes, path data with its arc
//! implementation notes, `use`), and where OpenSCAD departs from it, from
//! OpenSCAD's results for drawings of our own (never its source):
//!
//! - Every closed shape is filled, whatever `fill`, `stroke` or `fill-rule`
//!   say; a path's subpaths fill even-odd; shapes are united.
//! - Lengths: a plain number is 1/dpi inch (dpi 72 unless given), `px` is
//!   1/96 inch. With no `viewBox` the drawing is not scaled (a user unit is a
//!   millimetre) and y is flipped about the height; with one, it is mapped
//!   into the width and height as `preserveAspectRatio` says, except that
//!   the `viewBox`'s y is added where the specification subtracts it.
//! - A path subpath is filled when it is closed by `z`, ends where it
//!   starts, or follows a `z` in the same path; otherwise it is stroked.
//!   Lines and polylines are stroked (offset_curve.rs). A subpath drawn on
//!   after `z` with no move leaves out its first point.
//! - `display: none` hides (the `style` property over the attribute); text,
//!   style sheets, `visibility` and opacity draw or hide nothing.
//! - `use` draws only an element defined earlier inside `defs`.
//! - `id=` draws one element, `layer=` the Inkscape layers of that label.
//!   The chosen element is drawn though it or what holds it is hidden (an
//!   element inside `defs` at each `use` of it, hidden uses too); what is
//!   hidden inside it stays hidden.
//!
//! Refused by name, as no exact sketch curve or no observed rule stands for
//! them yet: stroked Béziers and stroked elliptical arcs (whose outlines are
//! offsets, not Béziers or ellipses), nested `svg`, and elements with no
//! outline rule (clip paths, masks, patterns, markers, symbols, images). A
//! stroke's round ends and joins under an uneven transform are the
//! elliptical arcs they are mapped to.

use std::collections::HashMap;

use super::drawing::{DrawingLoop, DrawingSegment};
use super::offset_curve::{self, Cap, Join, Pen, Travel};
use super::svg_xml::{self, Element};

/// How `import()` reads the drawing: only the element of id `id`, or the
/// Inkscape layers labelled `layer` (all when neither), plain lengths at
/// `dpi` dots per inch.
#[derive(Clone, Debug)]
pub struct SvgPlacement {
    pub id: Option<String>,
    pub layer: Option<String>,
    pub dpi: f64,
}

/// Ends nearer than this (in millimetres) are one joint: the sketch joins
/// ends within it, so a segment shorter would vanish there.
const SKETCH_JOIN: f64 = 1e-5;
/// The most `use` elements drawn, the deepest they nest, and the most
/// shapes drawn through them.
const MAX_USES: usize = 100_000;
const MAX_USE_DEPTH: usize = 64;
const MAX_USED_SHAPES: usize = 10_000;

/// An affine map `x' = a x + c y + e, y' = b x + d y + f`, as SVG writes it.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Affine([f64; 6]);

impl Affine {
    const IDENTITY: Affine = Affine([1.0, 0.0, 0.0, 1.0, 0.0, 0.0]);

    fn then(self, inner: Affine) -> Affine {
        let [a, b, c, d, e, f] = self.0;
        let [p, q, r, s, t, u] = inner.0;
        Affine([a * p + c * q, b * p + d * q, a * r + c * s, b * r + d * s, a * t + c * u + e, b * t + d * u + f])
    }

    fn at(&self, p: [f64; 2]) -> [f64; 2] {
        let [a, b, c, d, e, f] = self.0;
        [a * p[0] + c * p[1] + e, b * p[0] + d * p[1] + f]
    }

    fn linear(&self, v: [f64; 2]) -> [f64; 2] {
        let [a, b, c, d, ..] = self.0;
        [a * v[0] + c * v[1], b * v[0] + d * v[1]]
    }

    fn det(&self) -> f64 {
        self.0[0] * self.0[3] - self.0[1] * self.0[2]
    }

    /// The even scale of a map that keeps circles round, if it does.
    fn similarity(&self) -> Option<f64> {
        let (u, v) = (self.linear([1.0, 0.0]), self.linear([0.0, 1.0]));
        let (uu, vv, uv) = (u[0] * u[0] + u[1] * u[1], v[0] * v[0] + v[1] * v[1], u[0] * v[0] + u[1] * v[1]);
        ((uu - vv).abs() <= 1e-12 * uu.max(vv) && uv.abs() <= 1e-12 * uu.max(vv) && uu > 0.0).then(|| uu.sqrt())
    }
}

/// The filled regions of an SVG drawing (each a set of loops filled
/// even-odd; the regions are united), and warnings for what draws nothing.
pub fn read_svg(text: &str, placement: &SvgPlacement) -> Result<(Vec<Vec<DrawingLoop>>, Vec<String>), String> {
    let root = svg_xml::parse(text)?;
    if root.svg_name() != Some("svg") {
        return Err(format!("the root element is <{}>, not <svg>", root.name));
    }
    if !(placement.dpi.is_finite() && placement.dpi > 0.0) {
        return Err("dpi is not a positive number".into());
    }
    let viewport = viewport(&root, placement.dpi)?;
    let selected = placement.id.is_none() && placement.layer.is_none();
    let mut reader = Reader { placement, defs: HashMap::new(), regions: Vec::new(), warnings: Vec::new(), uses: 0, used_shapes: 0, found: selected };
    // A transform on the root is not applied (OpenSCAD applies none).
    let at = viewport;
    for child in &root.children {
        reader.walk(child, at, selected, 0)?;
    }
    if !reader.found {
        let what = match (&placement.id, &placement.layer) {
            (Some(id), _) => format!("no element has id '{id}'"),
            (_, Some(layer)) => format!("no layer is labelled '{layer}'"),
            _ => unreachable!("found() is true with no selection"),
        };
        reader.warnings.push(format!("{what}; nothing is drawn"));
    }
    Ok((reader.regions, reader.warnings))
}

/// The map from the root's user units to millimetres, y up.
fn viewport(root: &Element, dpi: f64) -> Result<Affine, String> {
    let unit = 25.4 / dpi;
    let view_box = match root.attribute("viewBox") {
        Some(text) => {
            let v = numbers(text)?;
            match v[..] {
                [x, y, w, h] if w > 0.0 && h > 0.0 => Some([x, y, w, h]),
                [_, _, w, h] if w == 0.0 || h == 0.0 => return Err("the viewBox has no area".into()),
                _ => return Err(format!("viewBox '{text}' is not four numbers with a positive width and height")),
            }
        }
        None => None,
    };
    let size = |name: &str, of: Option<f64>| -> Result<Option<f64>, String> {
        let Some(text) = root.attribute(name) else { return Ok(None) };
        let text = text.trim();
        if let Some(percent) = text.strip_suffix('%') {
            let p: f64 = percent.trim().parse().map_err(|_| format!("{name} '{text}' is not a length"))?;
            let of = of.ok_or_else(|| format!("{name} '{text}' is a percentage of no viewBox"))?;
            return Ok(Some(p / 100.0 * of));
        }
        length(text, unit).map(Some).map_err(|why| format!("{name}: {why}"))
    };
    match view_box {
        None => {
            let height = size("height", None)?.unwrap_or(0.0);
            Ok(Affine([1.0, 0.0, 0.0, -1.0, 0.0, height]))
        }
        Some([vx, vy, vw, vh]) => {
            let width = size("width", Some(vw * unit))?.unwrap_or(vw * unit);
            let height = size("height", Some(vh * unit))?.unwrap_or(vh * unit);
            let (mut sx, mut sy) = (width / vw, height / vh);
            let ratio = root.attribute("preserveAspectRatio").unwrap_or("xMidYMid meet").trim();
            let ratio = ratio.strip_prefix("defer").map(str::trim).unwrap_or(ratio);
            let mut words = ratio.split_whitespace();
            let align = words.next().unwrap_or("xMidYMid");
            let (fx, fy) = if align == "none" {
                (0.0, 0.0)
            } else {
                let place = |s: &str| match s {
                    "Min" => Some(0.0),
                    "Mid" => Some(0.5),
                    "Max" => Some(1.0),
                    _ => None,
                };
                let (x, y) = (align.get(1..4).and_then(place), align.get(5..8).and_then(place));
                let (Some(x), Some(y), true) = (x, y, align.len() == 8 && align.starts_with('x') && align[4..].starts_with('Y')) else {
                    return Err(format!("preserveAspectRatio '{ratio}' is not read"));
                };
                let s = match words.next() {
                    None | Some("meet") => sx.min(sy),
                    Some("slice") => sx.max(sy),
                    Some(other) => return Err(format!("preserveAspectRatio '{other}' is not read")),
                };
                (sx, sy) = (s, s);
                (x, y)
            };
            let tx = (width - sx * vw) * fx;
            let ty = (height - sy * vh) * fy;
            // x' = tx + sx (x - vx); y' = height - (ty + sy (y + vy)).
            Ok(Affine([sx, 0.0, 0.0, -sy, tx - sx * vx, height - ty - sy * vy]))
        }
    }
}

/// A length in millimetres: a plain number in `unit`, or with a unit.
fn length(text: &str, unit: f64) -> Result<f64, String> {
    let text = text.trim();
    let split = text.find(|c: char| c.is_ascii_alphabetic()).unwrap_or(text.len());
    let (number, suffix) = text.split_at(split);
    let value: f64 = number.trim().parse().map_err(|_| format!("'{text}' is not a length"))?;
    let scale = match suffix {
        "" => unit,
        "px" => 25.4 / 96.0,
        "pt" => 25.4 / 72.0,
        "pc" => 25.4 / 6.0,
        "mm" => 1.0,
        "cm" => 10.0,
        "in" => 25.4,
        other => return Err(format!("unit '{other}' of '{text}' is not read")),
    };
    let mm = value * scale;
    if mm.is_finite() { Ok(mm) } else { Err(format!("'{text}' is not a finite length")) }
}

/// The numbers of a list written with commas and spaces.
fn numbers(text: &str) -> Result<Vec<f64>, String> {
    let mut scan = Scanner { text: text.as_bytes(), at: 0 };
    let mut out = Vec::new();
    loop {
        scan.separators();
        if scan.at == scan.text.len() {
            return Ok(out);
        }
        out.push(scan.number().ok_or_else(|| format!("'{text}' is not a list of numbers"))?);
    }
}

/// An element's `transform` list, composed left to right.
fn transform(element: &Element) -> Result<Affine, String> {
    let Some(text) = element.attribute("transform") else { return Ok(Affine::IDENTITY) };
    let mut at = Affine::IDENTITY;
    let mut rest = text.trim();
    while !rest.is_empty() {
        let open = rest.find('(').ok_or_else(|| format!("transform '{text}' is not read"))?;
        let close = rest[open..].find(')').map(|k| open + k).ok_or_else(|| format!("transform '{text}' is not read"))?;
        let name = rest[..open].trim().trim_start_matches(',').trim();
        let v = numbers(&rest[open + 1..close])?;
        let step = match (name, v.len()) {
            ("matrix", 6) => Affine([v[0], v[1], v[2], v[3], v[4], v[5]]),
            ("translate", 1) => Affine([1.0, 0.0, 0.0, 1.0, v[0], 0.0]),
            ("translate", 2) => Affine([1.0, 0.0, 0.0, 1.0, v[0], v[1]]),
            ("scale", 1) => Affine([v[0], 0.0, 0.0, v[0], 0.0, 0.0]),
            ("scale", 2) => Affine([v[0], 0.0, 0.0, v[1], 0.0, 0.0]),
            ("rotate", 1 | 3) => {
                let (s, c) = turn(v[0]);
                let r = Affine([c, s, -s, c, 0.0, 0.0]);
                if v.len() == 3 {
                    Affine([1.0, 0.0, 0.0, 1.0, v[1], v[2]]).then(r).then(Affine([1.0, 0.0, 0.0, 1.0, -v[1], -v[2]]))
                } else {
                    r
                }
            }
            ("skewX", 1) => Affine([1.0, 0.0, v[0].to_radians().tan(), 1.0, 0.0, 0.0]),
            ("skewY", 1) => Affine([1.0, v[0].to_radians().tan(), 0.0, 1.0, 0.0, 0.0]),
            _ => return Err(format!("transform '{name}' with {} numbers is not read", v.len())),
        };
        at = at.then(step);
        rest = rest[close + 1..].trim();
    }
    if at.0.iter().all(|x| x.is_finite()) { Ok(at) } else { Err(format!("transform '{text}' is not finite")) }
}

/// The sine and cosine of a turn in degrees, exact at quarter turns.
fn turn(deg: f64) -> (f64, f64) {
    let quarter = deg / 90.0;
    if quarter == quarter.round() {
        match (quarter as i64).rem_euclid(4) {
            0 => (0.0, 1.0),
            1 => (1.0, 0.0),
            2 => (0.0, -1.0),
            _ => (-1.0, 0.0),
        }
    } else {
        deg.to_radians().sin_cos()
    }
}

/// A presentation property: the `style` declaration over the attribute.
fn property<'e>(element: &'e Element, name: &str) -> Option<&'e str> {
    let styled = element.attribute("style").and_then(|style| {
        style.split(';').filter_map(|d| d.split_once(':')).filter(|(n, _)| n.trim() == name).map(|(_, v)| v.trim()).last()
    });
    styled.or_else(|| element.attribute(name).map(str::trim))
}

struct Reader<'p, 'e> {
    placement: &'p SvgPlacement,
    /// Elements inside `defs` met so far, by id.
    defs: HashMap<&'e str, &'e Element>,
    regions: Vec<Vec<DrawingLoop>>,
    warnings: Vec<String>,
    uses: usize,
    /// Shapes drawn through `use`.
    used_shapes: usize,
    /// The element or layer `import()` chose was met.
    found: bool,
}

impl<'e> Reader<'_, 'e> {
    fn warn_once(&mut self, warning: String) {
        if !self.warnings.contains(&warning) {
            self.warnings.push(warning);
        }
    }

    fn register(&mut self, element: &'e Element) {
        if let Some(id) = element.attribute("id") {
            self.defs.entry(id).or_insert(element);
        }
        for child in &element.children {
            self.register(child);
        }
    }

    /// Draws `element` and what it holds, under `at`; `selected` when it is
    /// inside the element or layer `import()` chose.
    fn walk(&mut self, element: &'e Element, at: Affine, selected: bool, uses: usize) -> Result<(), String> {
        let Some(name) = element.svg_name() else { return Ok(()) };
        if name == "defs" {
            for child in &element.children {
                self.register(child);
            }
            return Ok(());
        }
        // The element `import()` chose is drawn though it, or what holds it,
        // is hidden; inside it, what is hidden stays hidden. Outside a
        // selection a hidden element is walked only to find the chosen one
        // (a hidden `use` of a chosen element still draws it).
        let hit = self.selects(element);
        let hidden = property(element, "display") == Some("none");
        if hidden && !hit && (selected || self.placement.id.is_none() && self.placement.layer.is_none()) {
            return Ok(());
        }
        let selected = selected || hit;
        // Nothing outside the selection is drawn: only what may hold it is walked.
        if !selected && !matches!(name, "g" | "use") {
            return Ok(());
        }
        let at = at.then(transform(element)?);
        match name {
            "g" => {
                for child in &element.children {
                    self.walk(child, at, selected, uses)?;
                }
            }
            "use" => {
                let href = element.attribute("href").or_else(|| element.attribute("xlink:href")).unwrap_or("");
                let Some(target) = href.strip_prefix('#').and_then(|id| self.defs.get(id).copied()) else {
                    self.warn_once(format!("<use> of '{href}' draws nothing: OpenSCAD draws only an element defined earlier inside <defs>"));
                    return Ok(());
                };
                self.uses += 1;
                if self.uses > MAX_USES || uses >= MAX_USE_DEPTH {
                    return Err(format!("<use> elements draw more than {MAX_USES} copies or nest past {MAX_USE_DEPTH} levels"));
                }
                let x = coordinate(element, "x")?;
                let y = coordinate(element, "y")?;
                let at = at.then(Affine([1.0, 0.0, 0.0, 1.0, x, y]));
                self.walk(target, at, selected, uses + 1)?;
            }
            "rect" | "circle" | "ellipse" | "polygon" | "path" => {
                if selected {
                    if uses > 0 {
                        self.used_shapes += 1;
                        if self.used_shapes > MAX_USED_SHAPES {
                            return Err(format!("<use> elements copy more than {MAX_USED_SHAPES} shapes"));
                        }
                    }
                    self.regions.extend(shape(element, name, &at)?);
                }
            }
            "line" | "polyline" => {
                if selected {
                    if uses > 0 {
                        self.used_shapes += 1;
                        if self.used_shapes > MAX_USED_SHAPES {
                            return Err(format!("<use> elements copy more than {MAX_USED_SHAPES} shapes"));
                        }
                    }
                    self.regions.extend(stroked_points(element, name, &at)?);
                }
            }
            "text" => {
                if selected {
                    self.warn_once("text is left out: OpenSCAD draws none from an SVG".into());
                }
            }
            "title" | "desc" | "metadata" | "style" | "script" | "linearGradient" | "radialGradient" | "filter" => {}
            "svg" => return Err("a nested <svg> is not read yet".into()),
            other => return Err(format!("the drawing holds a <{other}> element, which is not read yet")),
        }
        Ok(())
    }

    fn selects(&mut self, element: &Element) -> bool {
        let hit = match (&self.placement.id, &self.placement.layer) {
            (Some(id), _) => element.attribute("id") == Some(id),
            (None, Some(layer)) => {
                element.attribute("inkscape:groupmode") == Some("layer") && element.attribute("inkscape:label") == Some(layer)
            }
            (None, None) => false,
        };
        self.found |= hit;
        hit
    }
}

/// A numeric attribute in user units (0 when absent).
fn coordinate(element: &Element, name: &str) -> Result<f64, String> {
    match element.attribute(name).map(str::trim) {
        None | Some("") => Ok(0.0),
        Some(text) => {
            let text = text.strip_suffix("px").unwrap_or(text);
            let v: f64 = text.trim().parse().map_err(|_| format!("{name} '{text}' of <{}> is not a number in user units", element.name))?;
            if v.is_finite() { Ok(v) } else { Err(format!("{name} of <{}> is not finite", element.name)) }
        }
    }
}

/// The stroke of a line or polyline: one point (or all at one) is a square
/// of the stroke's width; no point draws nothing.
fn stroked_points(element: &Element, name: &str, at: &Affine) -> Result<Vec<Vec<DrawingLoop>>, String> {
    let mut points = match name {
        "line" => vec![[coordinate(element, "x1")?, coordinate(element, "y1")?], [coordinate(element, "x2")?, coordinate(element, "y2")?]],
        _ => point_list(element)?,
    };
    let Some(&first) = points.first() else { return Ok(Vec::new()) };
    points.dedup();
    let pen = pen(element);
    let tol = stroke_tolerance(at);
    let travels = offset_curve::weld(points.windows(2).map(|w| Travel::Line { a: w[0], b: w[1] }).collect(), tol);
    let loops = if travels.is_empty() { vec![offset_curve::dot_stroke(first, &pen)] } else { offset_curve::stroke(&travels, &pen, tol)? };
    // A stroke over itself unites.
    Ok(loops.into_iter().map(|l| stroke_in_mm(l, at)).collect())
}

/// A stroke property: the element's own attribute over its `style`
/// declaration (OpenSCAD reads neither from a parent, a `use` or a style
/// sheet).
fn stroke_property<'e>(element: &'e Element, name: &str) -> Option<&'e str> {
    element.attribute(name).or_else(|| {
        element.attribute("style").and_then(|style| {
            style.split(';').filter_map(|d| d.split_once(':')).filter(|(n, _)| n.trim() == name).map(|(_, v)| v.trim()).last()
        })
    })
}

/// How the element is stroked: a width that is not a plain positive number
/// (units, a percentage, spaces) is 1.
fn pen(element: &Element) -> Pen {
    let width = stroke_property(element, "stroke-width").and_then(|w| w.parse::<f64>().ok()).filter(|w| w.is_finite() && *w > 0.0).unwrap_or(1.0);
    let join = match stroke_property(element, "stroke-linejoin") {
        Some("round") => Join::Round,
        Some("bevel") => Join::Square,
        _ => Join::Miter,
    };
    let cap = match stroke_property(element, "stroke-linecap") {
        Some("round") => Cap::Round,
        Some("square") => Cap::Square,
        _ => Cap::Butt,
    };
    Pen { half: width / 2.0, join, cap }
}

/// The shortest stroke segment kept, in user units: one that `at` maps to at
/// most the sketch's joint.
fn stroke_tolerance(at: &Affine) -> f64 {
    let [a, b, c, d, ..] = at.0;
    SKETCH_JOIN / (a * a + b * b + c * c + d * d).sqrt().max(f64::MIN_POSITIVE)
}

/// A stroke's loop, drawn in user units, mapped into millimetres: its arcs
/// stay arcs under a move, a turn and an even scale, and become elliptical
/// arcs under the rest.
fn stroke_in_mm(ring: Vec<DrawingSegment>, at: &Affine) -> Vec<DrawingLoop> {
    let scale = at.similarity();
    let mirrored = scale.is_some() && at.det() < 0.0;
    let ring = ring
        .into_iter()
        .map(|g| match g {
            DrawingSegment::Arc { center, radius, a, b } if mirrored => DrawingSegment::Arc { center, radius, a: b, b: a },
            g => g,
        })
        .map(|g| g.moved(|p| at.at(p), |v| at.linear(v), scale))
        .collect();
    vec![DrawingLoop::Path(ring)]
}

fn point_list(element: &Element) -> Result<Vec<[f64; 2]>, String> {
    let v = numbers(element.attribute("points").unwrap_or(""))?;
    Ok(v.chunks_exact(2).map(|c| [c[0], c[1]]).collect())
}

/// The regions of one shape element, in millimetres: its filled loops and
/// the outlines of its stroked subpaths fill even-odd together, as OpenSCAD
/// fills them; a stroke drawn as pieces stands alone.
fn shape(element: &Element, name: &str, at: &Affine) -> Result<Vec<Vec<DrawingLoop>>, String> {
    let mut path = Outline::new(*at);
    match name {
        "rect" => {
            let (x, y) = (coordinate(element, "x")?, coordinate(element, "y")?);
            let (w, h) = (coordinate(element, "width")?, coordinate(element, "height")?);
            if w <= 0.0 || h <= 0.0 {
                return Ok(Vec::new());
            }
            let given = |n: &str| element.attribute(n).filter(|v| v.trim() != "auto").map(|_| coordinate(element, n)).transpose();
            let (rx, ry) = match (given("rx")?, given("ry")?) {
                (None, None) => (0.0, 0.0),
                (Some(r), None) | (None, Some(r)) => (r, r),
                (Some(a), Some(b)) => (a, b),
            };
            let (rx, ry) = (rx.max(0.0).min(w / 2.0), ry.max(0.0).min(h / 2.0));
            if rx > 0.0 && ry > 0.0 && rx != ry {
                // Quarters of the ellipse of radii rx, ry at each corner.
                let (u, v) = ([rx, 0.0], [0.0, ry]);
                path.move_to([x + rx, y]);
                path.line_to([x + w - rx, y]);
                path.ellipse_arc_about([x + w - rx, y + ry], u, v, [x + w, y + ry], true);
                path.line_to([x + w, y + h - ry]);
                path.ellipse_arc_about([x + w - rx, y + h - ry], u, v, [x + w - rx, y + h], true);
                path.line_to([x + rx, y + h]);
                path.ellipse_arc_about([x + rx, y + h - ry], u, v, [x, y + h - ry], true);
                path.line_to([x, y + ry]);
                path.ellipse_arc_about([x + rx, y + ry], u, v, [x + rx, y], true);
            } else if rx > 0.0 && ry > 0.0 {
                let r = rx;
                path.move_to([x + r, y]);
                path.line_to([x + w - r, y]);
                path.arc_about([x + w - r, y + r], r, [x + w, y + r], true);
                path.line_to([x + w, y + h - r]);
                path.arc_about([x + w - r, y + h - r], r, [x + w - r, y + h], true);
                path.line_to([x + r, y + h]);
                path.arc_about([x + r, y + h - r], r, [x, y + h - r], true);
                path.line_to([x, y + r]);
                path.arc_about([x + r, y + r], r, [x + r, y], true);
            } else {
                path.move_to([x, y]);
                path.line_to([x + w, y]);
                path.line_to([x + w, y + h]);
                path.line_to([x, y + h]);
            }
            path.close();
        }
        "circle" => {
            let c = [coordinate(element, "cx")?, coordinate(element, "cy")?];
            let r = coordinate(element, "r")?;
            return Ok(if r > 0.0 { vec![vec![round(at, c, r, r)]] } else { Vec::new() });
        }
        "ellipse" => {
            let c = [coordinate(element, "cx")?, coordinate(element, "cy")?];
            let (rx, ry) = (coordinate(element, "rx")?, coordinate(element, "ry")?);
            return Ok(if rx > 0.0 && ry > 0.0 { vec![vec![round(at, c, rx, ry)]] } else { Vec::new() });
        }
        "polygon" => {
            let points = point_list(element)?;
            for (k, p) in points.iter().enumerate() {
                if k == 0 { path.move_to(*p) } else { path.line_to(*p) }
            }
            path.close();
        }
        _ => path_data(element.attribute("d").unwrap_or(""), &mut path)?,
    }
    let (mut loops, open) = path.finish();
    let pen = pen(element);
    let tol = stroke_tolerance(at);
    let mut strokes: Vec<Vec<Vec<DrawingSegment>>> = Vec::new();
    for (start, segments) in open {
        // Back into the way the pen travelled, in user units.
        let mut here = start;
        let mut travels = Vec::with_capacity(segments.len());
        for g in segments {
            travels.push(match g {
                DrawingSegment::Line { a, b } => Travel::Line { a, b },
                DrawingSegment::Arc { center, radius, a, b } => {
                    // Stored counter-clockwise in millimetres.
                    let forward = a == here;
                    let (a, b) = if forward { (a, b) } else { (b, a) };
                    Travel::Arc { center, radius, a, b, ccw: forward == (at.det() > 0.0) }
                }
                DrawingSegment::Cubic { .. } => return Err("a stroked Bézier has no exact outline yet".into()),
                // A circular arc drawn under an uneven transform: round in
                // user units, where the stroke is drawn.
                DrawingSegment::EllipseArc { center, u, v, a, b } if u[1] == 0.0 && v[0] == 0.0 && u[0] == v[1] && u[0] > 0.0 => {
                    let forward = a == here;
                    let (a, b) = if forward { (a, b) } else { (b, a) };
                    Travel::Arc { center, radius: u[0], a, b, ccw: forward }
                }
                DrawingSegment::EllipseArc { .. } => return Err("a stroked elliptical arc has no exact outline yet".into()),
            });
            here = travels[travels.len() - 1].end();
        }
        let travels = offset_curve::weld(travels, tol);
        if !travels.is_empty() {
            strokes.push(offset_curve::stroke(&travels, &pen, tol)?);
        }
    }
    if loops.is_empty() && strokes.len() == 1 && strokes[0].len() > 1 {
        // One stroke over itself, alone: its pieces unite.
        return Ok(strokes.remove(0).into_iter().map(|ring| stroke_in_mm(ring, at)).collect());
    }
    for rings in strokes {
        let [ring] = <[_; 1]>::try_from(rings).map_err(|_| "a stroke that runs over itself, among other pieces of one path, is not built yet".to_string())?;
        loops.extend(stroke_in_mm(ring, at));
    }
    Ok(if loops.is_empty() { Vec::new() } else { vec![loops] })
}

/// A circle or ellipse of radii `rx`, `ry` about `c`, under `at`.
fn round(at: &Affine, c: [f64; 2], rx: f64, ry: f64) -> DrawingLoop {
    let center = at.at(c);
    match at.similarity() {
        Some(s) if rx == ry => DrawingLoop::Circle { center, radius: rx * s },
        _ => DrawingLoop::Ellipse { center, u: at.linear([rx, 0.0]), v: at.linear([0.0, ry]) },
    }
}

/// A subpath under construction, in user units: where it starts and where
/// the pen stands (an arc's segment may run against the subpath).
struct Subpath {
    start: [f64; 2],
    segments: Vec<DrawingSegment>,
    closed: bool,
}

/// The filled subpaths of one shape, mapped into millimetres as each is
/// finished.
struct Outline {
    at: Affine,
    current: Option<Subpath>,
    loops: Vec<DrawingLoop>,
    /// A `z` was met: later subpaths are filled too.
    after_close: bool,
    /// The subpaths left open, in user units: strokes.
    open: Vec<([f64; 2], Vec<DrawingSegment>)>,
    /// The pen, in user units.
    pen: [f64; 2],
}

impl Outline {
    fn new(at: Affine) -> Self {
        Outline { at, current: None, loops: Vec::new(), after_close: false, open: Vec::new(), pen: [0.0, 0.0] }
    }

    fn move_to(&mut self, p: [f64; 2]) {
        self.finish_current(false);
        self.current = Some(Subpath { start: p, segments: Vec::new(), closed: false });
        self.pen = p;
    }

    fn push(&mut self, g: DrawingSegment) {
        let pen = self.pen;
        self.current.get_or_insert_with(|| Subpath { start: pen, segments: Vec::new(), closed: false }).segments.push(g);
    }

    fn line_to(&mut self, p: [f64; 2]) {
        if self.pen != p {
            self.push(DrawingSegment::Line { a: self.pen, b: p });
        }
        self.pen = p;
    }

    fn cubic_to(&mut self, c1: [f64; 2], c2: [f64; 2], p: [f64; 2]) {
        let a = self.pen;
        if !(a == c1 && c1 == c2 && c2 == p) {
            self.push(DrawingSegment::Cubic { p: [a, c1, c2, p] });
        }
        self.pen = p;
    }

    /// A circular arc of radius `r` about `center` from the pen to `p`,
    /// turning the way user-space angles grow when `positive`. Under an
    /// uneven transform it is the elliptical arc it is mapped to.
    fn arc_about(&mut self, center: [f64; 2], r: f64, p: [f64; 2], positive: bool) {
        if self.at.similarity().is_none() {
            return self.ellipse_arc_about(center, [r, 0.0], [0.0, r], p, positive);
        }
        let a = self.pen;
        if a == p {
            return;
        }
        // The segment runs counter-clockwise in millimetres: from the pen
        // when the turn and the map's handedness agree, else from `p`.
        let ccw = positive == (self.at.det() > 0.0);
        let (from, to) = if ccw { (a, p) } else { (p, a) };
        self.push(DrawingSegment::Arc { center, radius: r, a: from, b: to });
        self.pen = p;
    }

    /// An arc of the ellipse `center + u cos t + v sin t` (in user units,
    /// `v` a quarter turn the way angles grow from `u`) from the pen to `p`,
    /// its parameter growing when `positive`.
    fn ellipse_arc_about(&mut self, center: [f64; 2], u: [f64; 2], v: [f64; 2], p: [f64; 2], positive: bool) {
        let a = self.pen;
        if a == p {
            return;
        }
        let (from, to) = if positive { (a, p) } else { (p, a) };
        self.push(DrawingSegment::EllipseArc { center, u, v, a: from, b: to });
        self.pen = p;
    }

    fn close(&mut self) {
        if let Some(sub) = &mut self.current {
            sub.closed = true;
            self.pen = sub.start;
        }
        self.after_close = true;
        self.finish_current(true);
    }

    /// Ends the subpath being drawn: filled when closed, ending where it
    /// starts, or after a `z`; otherwise a stroke.
    fn finish_current(&mut self, closing: bool) {
        let Some(sub) = self.current.take() else { return };
        if sub.segments.is_empty() {
            return;
        }
        if !(closing || sub.closed || self.after_close || sub.start == self.pen) {
            self.open.push((sub.start, sub.segments));
            return;
        }
        let at = self.at;
        let scale = at.similarity();
        let segments = sub.segments.into_iter().map(|g| g.moved(|p| at.at(p), |v| at.linear(v), scale));
        // Welded into one loop in millimetres: segments too short for the
        // sketch are left out, their neighbours meeting at one point. Each
        // segment runs on from where the last one ended; an arc may run
        // backward along the loop.
        let tiny = |g: &DrawingSegment| match g {
            DrawingSegment::Cubic { p } => p.iter().all(|q| near(*q, p[0])),
            _ => near(g.start(), g.end()),
        };
        let begin = at.at(sub.start);
        let mut here = begin;
        let mut ring: Vec<DrawingSegment> = Vec::new();
        for g in segments.filter(|g| !tiny(g)) {
            let (s, e) = (g.start(), g.end());
            let forward = near(s, here) || !near(e, here);
            ring.push(if forward { g.with_ends(here, e) } else { g.with_ends(s, here) });
            here = if forward { e } else { s };
        }
        if ring.is_empty() {
            return;
        }
        if near(here, begin) {
            let g = ring.pop().expect("not empty");
            ring.push(if g.end() == here { g.with_ends(g.start(), begin) } else { g.with_ends(begin, g.end()) });
        } else {
            ring.push(DrawingSegment::Line { a: here, b: begin });
        }
        if !flat(&ring) {
            self.loops.push(DrawingLoop::Path(ring));
        }
    }

    /// The filled loops, and the open subpaths (where each starts, and its
    /// segments in user units).
    fn finish(mut self) -> (Vec<DrawingLoop>, Vec<([f64; 2], Vec<DrawingSegment>)>) {
        self.finish_current(false);
        (self.loops, self.open)
    }
}

fn near(p: [f64; 2], q: [f64; 2]) -> bool {
    (p[0] - q[0]).abs() <= SKETCH_JOIN && (p[1] - q[1]).abs() <= SKETCH_JOIN
}

/// Whether a loop encloses nothing: all its points (a Bézier's control
/// points too) lie on one line, as a filled two-point subpath does.
fn flat(ring: &[DrawingSegment]) -> bool {
    if ring.iter().any(|g| matches!(g, DrawingSegment::Arc { .. } | DrawingSegment::EllipseArc { .. })) {
        return false;
    }
    let points: Vec<[f64; 2]> = ring
        .iter()
        .flat_map(|g| match *g {
            DrawingSegment::Cubic { p } => p.to_vec(),
            g => vec![g.start(), g.end()],
        })
        .collect();
    let o = points[0];
    let Some(far) = points.iter().copied().max_by(|a, b| {
        let d = |q: &[f64; 2]| (q[0] - o[0]).hypot(q[1] - o[1]);
        d(a).total_cmp(&d(b))
    }) else {
        return true;
    };
    let (dx, dy) = (far[0] - o[0], far[1] - o[1]);
    let len = dx.hypot(dy);
    len == 0.0 || points.iter().all(|q| ((q[0] - o[0]) * dy - (q[1] - o[1]) * dx).abs() <= 1e-12 * len * len)
}

/// Reads path data into `path`.
fn path_data(d: &str, path: &mut Outline) -> Result<(), String> {
    let mut scan = Scanner { text: d.as_bytes(), at: 0 };
    let mut command = 0u8;
    // The last cubic or quadratic control point, for S and T.
    let mut last_cubic: Option<[f64; 2]> = None;
    let mut last_quad: Option<[f64; 2]> = None;
    let mut after_z = false;
    loop {
        scan.separators();
        if scan.at == scan.text.len() {
            return Ok(());
        }
        let byte = scan.text[scan.at];
        if byte.is_ascii_alphabetic() {
            command = byte;
            scan.at += 1;
            if command == b'z' || command == b'Z' {
                path.close();
                after_z = true;
                last_cubic = None;
                last_quad = None;
                continue;
            }
        } else if command == 0 || command == b'z' || command == b'Z' {
            return Err(format!("path data '{}' does not start with a command", clip(d)));
        }
        let relative = command.is_ascii_lowercase();
        let pen = path.pen;
        let rel = |p: [f64; 2]| if relative { [pen[0] + p[0], pen[1] + p[1]] } else { p };
        let pair = |scan: &mut Scanner| -> Result<[f64; 2], String> {
            let x = scan.number_after_separators().ok_or_else(|| format!("path data '{}' is not read", clip(d)))?;
            let y = scan.number_after_separators().ok_or_else(|| format!("path data '{}' is not read", clip(d)))?;
            Ok([x, y])
        };
        let upper = command.to_ascii_uppercase();
        if after_z && upper != b'M' {
            // Drawn on from a closed subpath with no move: OpenSCAD leaves
            // out the subpath's first point, which is exact only for lines.
            if !matches!(upper, b'L' | b'H' | b'V') {
                return Err("a curve is drawn on from a closed subpath with no move, which OpenSCAD reads without its first point".into());
            }
        }
        let (mut cubic, mut quad) = (None, None);
        match upper {
            b'M' => {
                let p = rel(pair(&mut scan)?);
                path.move_to(p);
                // Further pairs are lines.
                command = if relative { b'l' } else { b'L' };
            }
            b'L' | b'H' | b'V' => {
                let p = match upper {
                    b'L' => rel(pair(&mut scan)?),
                    b'H' => {
                        let x = scan.number_after_separators().ok_or_else(|| format!("path data '{}' is not read", clip(d)))?;
                        [if relative { pen[0] + x } else { x }, pen[1]]
                    }
                    _ => {
                        let y = scan.number_after_separators().ok_or_else(|| format!("path data '{}' is not read", clip(d)))?;
                        [pen[0], if relative { pen[1] + y } else { y }]
                    }
                };
                if after_z {
                    path.move_to(p);
                } else {
                    path.line_to(p);
                }
            }
            b'C' | b'S' => {
                let c1 = if upper == b'C' {
                    rel(pair(&mut scan)?)
                } else {
                    last_cubic.map_or(pen, |c| [2.0 * pen[0] - c[0], 2.0 * pen[1] - c[1]])
                };
                let c2 = rel(pair(&mut scan)?);
                let p = rel(pair(&mut scan)?);
                path.cubic_to(c1, c2, p);
                cubic = Some(c2);
            }
            b'Q' | b'T' => {
                let q = if upper == b'Q' {
                    rel(pair(&mut scan)?)
                } else {
                    last_quad.map_or(pen, |c| [2.0 * pen[0] - c[0], 2.0 * pen[1] - c[1]])
                };
                let p = rel(pair(&mut scan)?);
                // The cubic a quadratic is, exactly.
                let c1 = [pen[0] + 2.0 / 3.0 * (q[0] - pen[0]), pen[1] + 2.0 / 3.0 * (q[1] - pen[1])];
                let c2 = [p[0] + 2.0 / 3.0 * (q[0] - p[0]), p[1] + 2.0 / 3.0 * (q[1] - p[1])];
                path.cubic_to(c1, c2, p);
                quad = Some(q);
            }
            b'A' => {
                let rx = scan.number_after_separators().ok_or_else(|| format!("path data '{}' is not read", clip(d)))?;
                let ry = scan.number_after_separators().ok_or_else(|| format!("path data '{}' is not read", clip(d)))?;
                let turn = scan.number_after_separators().ok_or_else(|| format!("path data '{}' is not read", clip(d)))?;
                let large = scan.flag()?;
                let sweep = scan.flag()?;
                let p = rel(pair(&mut scan)?);
                arc(path, rx, ry, turn, large, sweep, p);
            }
            other => return Err(format!("path command '{}' is not read", other as char)),
        }
        after_z = false;
        last_cubic = cubic;
        last_quad = quad;
    }
}

/// An arc command, from the specification's endpoint-to-centre conversion
/// (its radii scaled up when too small to reach), `turn` the x-axis
/// rotation in degrees.
fn arc(path: &mut Outline, rx: f64, ry: f64, turn: f64, large: bool, sweep: bool, p: [f64; 2]) {
    let a = path.pen;
    if a == p {
        return;
    }
    let (rx, ry) = (rx.abs(), ry.abs());
    if rx == 0.0 || ry == 0.0 {
        return path.line_to(p);
    }
    if rx == ry {
        let h = [(a[0] - p[0]) / 2.0, (a[1] - p[1]) / 2.0];
        let d2 = h[0] * h[0] + h[1] * h[1];
        let mut r = rx;
        if d2 > r * r {
            r = d2.sqrt();
        }
        let k = ((r * r - d2) / d2).max(0.0).sqrt() * if large == sweep { -1.0 } else { 1.0 };
        let center = [k * h[1] + (a[0] + p[0]) / 2.0, -k * h[0] + (a[1] + p[1]) / 2.0];
        return path.arc_about(center, r, p, sweep);
    }
    let (sin, cos) = turn.to_radians().sin_cos();
    // The half chord in the ellipse's own axes.
    let h = [(a[0] - p[0]) / 2.0, (a[1] - p[1]) / 2.0];
    let x1 = cos * h[0] + sin * h[1];
    let y1 = -sin * h[0] + cos * h[1];
    let lambda = (x1 / rx).powi(2) + (y1 / ry).powi(2);
    let (rx, ry) = if lambda > 1.0 { (rx * lambda.sqrt(), ry * lambda.sqrt()) } else { (rx, ry) };
    let (rx2, ry2) = (rx * rx, ry * ry);
    let num = rx2 * ry2 - rx2 * y1 * y1 - ry2 * x1 * x1;
    let den = rx2 * y1 * y1 + ry2 * x1 * x1;
    let k = (num / den).max(0.0).sqrt() * if large == sweep { -1.0 } else { 1.0 };
    let (cx1, cy1) = (k * rx * y1 / ry, -k * ry * x1 / rx);
    let center = [cos * cx1 - sin * cy1 + (a[0] + p[0]) / 2.0, sin * cx1 + cos * cy1 + (a[1] + p[1]) / 2.0];
    path.ellipse_arc_about(center, [rx * cos, rx * sin], [-ry * sin, ry * cos], p, sweep);
}

/// A scanner over path data and number lists.
struct Scanner<'t> {
    text: &'t [u8],
    at: usize,
}

impl Scanner<'_> {
    fn separators(&mut self) {
        while self.at < self.text.len() && matches!(self.text[self.at], b' ' | b'\t' | b'\n' | b'\r' | b',') {
            self.at += 1;
        }
    }

    fn number_after_separators(&mut self) -> Option<f64> {
        self.separators();
        self.number()
    }

    /// A number as SVG writes it: sign, digits, fraction, exponent.
    fn number(&mut self) -> Option<f64> {
        let start = self.at;
        let t = self.text;
        let mut i = self.at;
        if i < t.len() && (t[i] == b'+' || t[i] == b'-') {
            i += 1;
        }
        let digits = |i: &mut usize| {
            let s = *i;
            while *i < t.len() && t[*i].is_ascii_digit() {
                *i += 1;
            }
            *i > s
        };
        let whole = digits(&mut i);
        let mut fraction = false;
        if i < t.len() && t[i] == b'.' {
            i += 1;
            fraction = digits(&mut i);
        }
        if !whole && !fraction {
            return None;
        }
        if i < t.len() && (t[i] == b'e' || t[i] == b'E') {
            let mut j = i + 1;
            if j < t.len() && (t[j] == b'+' || t[j] == b'-') {
                j += 1;
            }
            if digits(&mut j) {
                i = j;
            }
        }
        let v: f64 = std::str::from_utf8(&t[start..i]).ok()?.parse().ok()?;
        self.at = i;
        v.is_finite().then_some(v)
    }

    /// An arc flag: one `0` or `1`. A flag run together with a digit or a
    /// point after it (`a10 10 0 1120 0`) is refused: OpenSCAD draws no such
    /// path (a sign after it, `0 1-20`, it reads).
    fn flag(&mut self) -> Result<bool, String> {
        self.separators();
        let f = match self.text.get(self.at) {
            Some(b'0') => false,
            Some(b'1') => true,
            _ => return Err("an arc flag is not 0 or 1".into()),
        };
        self.at += 1;
        if self.text.get(self.at).is_some_and(|c| c.is_ascii_digit() || *c == b'.') {
            return Err("arc flags are run together with the numbers after them, which OpenSCAD does not read".into());
        }
        Ok(f)
    }
}

fn clip(d: &str) -> String {
    let mut s: String = d.chars().take(40).collect();
    if d.chars().count() > 40 {
        s.push('…');
    }
    s
}
