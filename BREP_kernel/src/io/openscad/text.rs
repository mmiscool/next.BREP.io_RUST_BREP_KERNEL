//! `text()`: a string laid out in a font as OpenSCAD lays it out, each glyph's
//! outline read exactly (its lines, and its quadratic and cubic curves as
//! Bézier curves; a quadratic is raised to the cubic that is the same curve).
//!
//! The layout, as the OpenSCAD binary shows it, is made in units of
//! `size / 100000`. One em is 138,889 of them; a TrueType font's outlines are
//! drawn at 138,880 (`1.3888 × size`). Every length read from the font is
//! rounded to a whole unit. The glyphs follow one another by their advances with the font's pair kerning
//! (the `kern` feature of its positioning table, else its old kerning table),
//! every advance times `spacing`; `rtl` lays the glyphs right to left, `ttb`
//! and `btt` down or up a column (see [`in_column`]). Along the line the alignment
//! moves it by its advance (`halign` of a row, `valign` of a column: left or
//! top by nothing, centre by half, right or bottom by all of it), across the
//! line by its glyphs' box, each glyph's rounded outward to a grid of 64 units
//! in its own place (`valign` of a row, `halign` of a column;
//! baseline, and a column's centre, by nothing). A character the font lacks draws the font's missing glyph.
//! Scripts whose letters change shape with their neighbours, and combining
//! marks, need a shaping engine; they are refused by name.

use ttf_parser::gpos::{PairAdjustment, PositioningSubtable};
use ttf_parser::gsub::{SingleSubstitution, SubstitutionSubtable};
use ttf_parser::opentype_layout::{ChainedContextLookup, ContextLookup};
use ttf_parser::{Face, GlyphId, OutlineBuilder, Rect, Tag};

use super::drawing::{DrawingLoop, DrawingSegment};

/// The units of the layout in a text of size 1.
const UNITS_PER_SIZE: f64 = 100_000.0;
/// OpenSCAD's em in those units, and the one it draws a TrueType font at.
const EM: i64 = 138_889;
const TRUETYPE_DRAWN_EM: i64 = 138_880;
/// The grid each glyph's box is rounded outward to.
const BOX_GRID: f64 = 64.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextDirection {
    LeftToRight,
    RightToLeft,
    TopToBottom,
    BottomToTop,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextHAlign {
    Left,
    Center,
    Right,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum TextVAlign {
    Top,
    Center,
    Baseline,
    Bottom,
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct TextLayout {
    pub size: f64,
    pub spacing: f64,
    pub direction: TextDirection,
    pub halign: TextHAlign,
    pub valign: TextVAlign,
    /// The OpenType script whose kerning applies (OpenSCAD's `script`,
    /// Latin unless the program says otherwise).
    pub script: [u8; 4],
}

/// Whether a font's style is the one a program names, case aside, as font
/// names are matched: a plain face may call itself Regular, Book, Normal,
/// Roman or Plain.
pub fn same_style(font: &str, named: &str) -> bool {
    let plain = |s: &str| ["regular", "book", "normal", "roman", "plain"].iter().any(|p| s.eq_ignore_ascii_case(p));
    font.eq_ignore_ascii_case(named) || (plain(font) && plain(named))
}

/// The family and style a font file names itself by (its typographic names
/// where it has them, else its plain ones). `None` when it is no font.
pub fn font_names(data: &[u8]) -> Option<(String, String)> {
    let face = Face::parse(data, 0).ok()?;
    let name = |ids: [u16; 2]| {
        ids.iter().find_map(|&id| face.names().into_iter().filter(|n| n.name_id == id && n.is_unicode()).find_map(|n| n.to_string()))
    };
    Some((name([16, 1])?, name([17, 2]).unwrap_or_else(|| "Regular".to_string())))
}

/// The first character of `text` that needs a shaping engine, if any: a
/// letter of a script written right to left or whose letters join or reorder
/// (Hebrew, Arabic, Syriac, the Indic scripts and their neighbours, Tibetan,
/// Mongolian), or a combining mark placed on the letter before it.
pub fn needs_shaping(text: &str) -> Option<char> {
    text.chars().find(|&c| {
        matches!(c as u32,
            0x0300..=0x036F | 0x0483..=0x0489 | 0x0590..=0x08FF | 0x0900..=0x0DFF
            | 0x0F00..=0x0FFF | 0x1000..=0x109F | 0x1780..=0x18AF | 0x1A00..=0x1AFF | 0x1B00..=0x1CFF
            | 0x1DC0..=0x1DFF | 0x20D0..=0x20FF | 0xA800..=0xABFF | 0xFB1D..=0xFDFF | 0xFE00..=0xFE2F
            | 0xFE70..=0xFEFF | 0x10A00..=0x10A5F | 0x11000..=0x111FF)
    })
}

/// A glyph where the layout puts it, its outline in font units.
struct Placed {
    outline: Outline,
    from: char,
    origin: [f64; 2],
}

/// A text laid out, in units of `size / 100000`.
struct Line {
    /// The glyphs that draw something.
    glyphs: Vec<Placed>,
    /// Units in a font unit, as the outlines are drawn.
    drawn: f64,
    /// The glyphs' box before the alignment, [left, bottom, right, top].
    ink: Option<[f64; 4]>,
    /// The lowest and highest any glyph reaches from its own baseline.
    reach: [f64; 2],
    /// The way from the first glyph's place to the one after the last.
    advance: [f64; 2],
    /// Where the alignment moves the text.
    offset: [f64; 2],
}

/// What `textmetrics()` gives, in the program's units.
pub struct TextMeasures {
    pub position: [f64; 2],
    pub size: [f64; 2],
    pub ascent: f64,
    pub descent: f64,
    pub offset: [f64; 2],
    pub advance: [f64; 2],
}

/// What `fontmetrics()` gives, in the program's units.
pub struct FontMeasures {
    /// Ascent and descent the font asks for, and those of its tallest glyphs.
    pub nominal: [f64; 2],
    pub max: [f64; 2],
    pub interline: f64,
}

/// `v` font units where the em is `em`, rounded to a whole unit by way of
/// OpenSCAD's scale (a multiple of 1/65536).
fn scaled(face: &Face, v: i64, em: i64) -> f64 {
    let per_em = i64::from(face.units_per_em());
    let scale = (em * 65536 + per_em / 2) / per_em;
    (v.signum() * ((v.abs() * scale + 0x8000) >> 16)) as f64
}

/// The glyph's place in a column whose pen stands at the origin, and how far
/// down the next one goes. Across, the pen is the middle of its advance. A
/// font with vertical measures gives the glyph's own step and the space above
/// it; else the step is the font's typographic height (ascender less
/// descender) and half the space the glyph leaves in it (in whole font units)
/// stands above. A font of PostScript outlines without them has the corner of
/// the glyph's box at the pen.
fn in_column(face: &Face, g: GlyphId, b: Option<Rect>, truetype: bool) -> ([f64; 2], f64) {
    let em = |v: i64| scaled(face, v, EM);
    let [left, low, high] = b.map_or([0; 3], |b| [b.x_min, b.y_min, b.y_max].map(i64::from));
    let half = -(em(i64::from(face.glyph_hor_advance(g).unwrap_or(0))) / 2.0).floor();
    if let (Some(step), Some(above)) = (face.glyph_ver_advance(g), face.glyph_ver_side_bearing(g)) {
        return ([half, -em(above.into()) - em(high)], em(step.into()));
    }
    let step = i64::from(face.typographic_ascender().unwrap_or(face.ascender())) - i64::from(face.typographic_descender().unwrap_or(face.descender()));
    if !truetype {
        return ([-em(left), -em(high)], em(step));
    }
    ([half, -em((step - (high - low)).div_euclid(2)) - em(high)], em(step))
}

/// Lays `text` out in the font of `face`.
fn place(face: &Face, text: &str, layout: &TextLayout) -> Result<Line, String> {
    if let Some(c) = needs_shaping(text) {
        return Err(format!("the character U+{:04X} needs a shaping engine (its script runs right to left, or joins or places its letters by their neighbours)", c as u32));
    }
    let truetype = face.tables().glyf.is_some();
    let drawn_em = if truetype { TRUETYPE_DRAWN_EM } else { EM };
    // Right to left, the line is turned round before the font's substitutions
    // and then laid out left to right; a column makes only those that are
    // not for a line.
    let vertical = matches!(layout.direction, TextDirection::TopToBottom | TextDirection::BottomToTop);
    let mut line: Vec<(GlyphId, char)> = text.chars().map(|c| (face.glyph_index(c).unwrap_or(GlyphId(0)), c)).collect();
    if layout.direction == TextDirection::RightToLeft {
        line.reverse();
    }
    let mut line = substituted(face, Tag::from_bytes(&layout.script), line, !vertical)?;
    if layout.direction == TextDirection::BottomToTop {
        line.reverse();
    }
    let kerning = Kerning::of(face, Tag::from_bytes(&layout.script));
    let mut glyphs = Vec::new();
    let mut ink: Option<[f64; 4]> = None;
    let mut reach = [f64::INFINITY, f64::NEG_INFINITY];
    let mut pen = [0.0f64; 2];
    for (k, &(g, from)) in line.iter().enumerate() {
        let mut outline = Outline::default();
        let b = face.outline_glyph(g, &mut outline);
        let (from_pen, step) = if vertical {
            let (at, down) = in_column(face, g, b, truetype);
            (at, [0.0, -down])
        } else {
            let kern = line.get(k + 1).map_or(0.0, |&(next, _)| kerning.between(g, next));
            ([0.0; 2], [scaled(face, face.glyph_hor_advance(g).unwrap_or(0).into(), EM) + scaled(face, kern.round() as i64, EM), 0.0])
        };
        let at = [0, 1].map(|i| pen[i] + from_pen[i]);
        pen = [0, 1].map(|i| pen[i] + step[i] * layout.spacing);
        let Some(b) = b else { continue };
        // A TrueType outline stands at its left side bearing, wherever its
        // own points put it.
        let shift = face.glyph_hor_side_bearing(g).filter(|_| truetype).map_or(0, |lsb| i64::from(lsb) - i64::from(b.x_min));
        let edge = |v: i64| scaled(face, v, drawn_em) / BOX_GRID;
        let own = [
            edge(i64::from(b.x_min) + shift).floor() * BOX_GRID,
            edge(b.y_min.into()).floor() * BOX_GRID,
            edge(i64::from(b.x_max) + shift).ceil() * BOX_GRID,
            edge(b.y_max.into()).ceil() * BOX_GRID,
        ];
        let here = [at[0] + own[0], at[1] + own[1], at[0] + own[2], at[1] + own[3]];
        ink = Some(ink.map_or(here, |i| [i[0].min(here[0]), i[1].min(here[1]), i[2].max(here[2]), i[3].max(here[3])]));
        reach = [reach[0].min(own[1]), reach[1].max(own[3])];
        let origin = [at[0] + shift as f64 * drawn_em as f64 / f64::from(face.units_per_em()), at[1]];
        glyphs.push(Placed { outline, from, origin });
    }
    // In the order of the text.
    if layout.direction == TextDirection::BottomToTop {
        glyphs.reverse();
    }
    // Along the line the advances place it, across the line the glyphs' box
    // (a column is already centred across).
    let offset = match ink {
        None => [0.0; 2],
        Some(ink) if vertical => [
            match layout.halign {
                TextHAlign::Left => -ink[0],
                TextHAlign::Center => 0.0,
                TextHAlign::Right => -ink[2],
            },
            match layout.valign {
                TextVAlign::Top | TextVAlign::Baseline => 0.0,
                TextVAlign::Center => -pen[1] / 2.0,
                TextVAlign::Bottom => -pen[1],
            },
        ],
        Some(ink) => [
            match layout.halign {
                TextHAlign::Left => 0.0,
                TextHAlign::Center => -pen[0] / 2.0,
                TextHAlign::Right => -pen[0],
            },
            match layout.valign {
                TextVAlign::Baseline => 0.0,
                TextVAlign::Top => -ink[3],
                TextVAlign::Center => -(ink[1] + ink[3]) / 2.0,
                TextVAlign::Bottom => -ink[1],
            },
        ],
    };
    // No zero with a sign: a program can print it.
    let offset = offset.map(|v| v + 0.0);
    let reach = if ink.is_some() { reach } else { [0.0; 2] };
    Ok(Line { glyphs, drawn: drawn_em as f64 / f64::from(face.units_per_em()), ink, reach, advance: pen, offset })
}

fn face(data: &[u8]) -> Result<Face<'_>, String> {
    Face::parse(data, 0).map_err(|e| format!("the font cannot be read ({e})"))
}

/// The glyphs of `text` laid out in the font `data`, one region of closed
/// outlines each (a glyph with no outline, a space, only moves the next on).
pub fn lay_out(data: &[u8], text: &str, layout: &TextLayout) -> Result<Vec<Vec<DrawingLoop>>, String> {
    let line = place(&face(data)?, text, layout)?;
    let unit = layout.size / UNITS_PER_SIZE;
    line.glyphs
        .into_iter()
        .map(|Placed { outline, from, origin }| {
            let loops = nonzero(outline.loops).ok_or_else(|| format!("the glyph for '{from}' is drawn with outlines that cross one another, which are not filled yet"))?;
            let at = |p: [f64; 2]| [0, 1].map(|i| (p[i] * line.drawn + origin[i] + line.offset[i]) * unit);
            Ok(loops.into_iter().map(|segments| DrawingLoop::Path(segments.into_iter().map(|s| s.moved(at, |v| v, None)).collect())).collect())
        })
        .collect()
}

/// `text` measured as [`lay_out`] places it.
pub fn measure(data: &[u8], text: &str, layout: &TextLayout) -> Result<TextMeasures, String> {
    let line = place(&face(data)?, text, layout)?;
    let unit = if text.is_empty() { 0.0 } else { layout.size / UNITS_PER_SIZE };
    let ink = line.ink.unwrap_or([0.0; 4]);
    let both = |f: &dyn Fn(usize) -> f64| [f(0) * unit, f(1) * unit];
    Ok(TextMeasures {
        position: both(&|i| ink[i] + line.offset[i]),
        size: both(&|i| ink[i + 2] - ink[i]),
        ascent: line.reach[1] * unit,
        descent: line.reach[0] * unit,
        offset: both(&|i| line.offset[i]),
        advance: both(&|i| line.advance[i]),
    })
}

/// The heights of the font `data` at `size`.
pub fn font_measures(data: &[u8], size: f64) -> Result<FontMeasures, String> {
    let face = face(data)?;
    let em = |v: i64| scaled(&face, v, EM) * size / UNITS_PER_SIZE;
    let [ascent, descent, gap] = [face.ascender(), face.descender(), face.line_gap()].map(i64::from);
    let tallest = face.global_bounding_box();
    Ok(FontMeasures { nominal: [em(ascent), em(descent)], max: [em(tallest.y_max.into()), em(tallest.y_min.into())], interline: em(ascent - descent + gap) })
}

/// A glyph's outlines filled as a font fills them, where the winding about a
/// point is not zero, as outlines that are filled even-odd: those where the
/// fill changes, going in from the outlines around them. `None` when two
/// cross one another, or when one lies wholly along another. Which outline
/// lies in which is read from the outlines drawn as fine polygons, at a
/// corner of one clear of the other; the outlines kept are the font's own.
fn nonzero(loops: Vec<Vec<DrawingSegment>>) -> Option<Vec<Vec<DrawingSegment>>> {
    if loops.len() < 2 {
        return Some(loops);
    }
    let rings: Vec<Vec<[f64; 2]>> = loops
        .iter()
        .map(|segments| {
            let mut ring = Vec::new();
            for s in segments {
                match s {
                    DrawingSegment::Cubic { p } => ring.extend((0..16).map(|k| {
                        let t = f64::from(k) / 16.0;
                        let m = 1.0 - t;
                        let (a, b, c, d) = (m * m * m, 3.0 * m * m * t, 3.0 * m * t * t, t * t * t);
                        [a * p[0][0] + b * p[1][0] + c * p[2][0] + d * p[3][0], a * p[0][1] + b * p[1][1] + c * p[2][1] + d * p[3][1]]
                    })),
                    _ => ring.push(s.start()),
                }
            }
            ring
        })
        .collect();
    let sides = |r: &[[f64; 2]]| (0..r.len()).map(|i| (r[i], r[(i + 1) % r.len()])).collect::<Vec<_>>();
    let turn = |a: [f64; 2], b: [f64; 2], c: [f64; 2]| (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    for i in 0..rings.len() {
        for j in i + 1..rings.len() {
            for (a, b) in sides(&rings[i]) {
                for &(c, d) in &sides(&rings[j]) {
                    if turn(a, b, c) * turn(a, b, d) < 0.0 && turn(c, d, a) * turn(c, d, b) < 0.0 {
                        return None;
                    }
                }
            }
        }
    }
    let area = |r: &[[f64; 2]]| sides(r).iter().map(|(a, b)| a[0] * b[1] - b[0] * a[1]).sum::<f64>() / 2.0;
    let inside = |p: [f64; 2], r: &[[f64; 2]]| {
        sides(r).iter().filter(|(a, b)| (a[1] > p[1]) != (b[1] > p[1]) && p[0] < a[0] + (p[1] - a[1]) * (b[0] - a[0]) / (b[1] - a[1])).count() % 2 == 1
    };
    let on = |p: [f64; 2], r: &[[f64; 2]]| {
        sides(r).iter().any(|&(a, b)| {
            let (d, len) = ([b[0] - a[0], b[1] - a[1]], ((b[0] - a[0]).powi(2) + (b[1] - a[1]).powi(2)).sqrt());
            let t = ((p[0] - a[0]) * d[0] + (p[1] - a[1]) * d[1]) / (len * len).max(f64::MIN_POSITIVE);
            (-1e-9..=1.0 + 1e-9).contains(&t) && turn(a, b, p).abs() <= 1e-6 * len.max(1.0)
        })
    };
    // Whether ring `i` lies in ring `j`, read at a corner of `i` clear of `j`.
    let within = |i: usize, j: usize| rings[i].iter().find(|&&p| !on(p, &rings[j])).map(|&p| inside(p, &rings[j]));
    let areas: Vec<f64> = rings.iter().map(|r| area(r)).collect();
    // Each outline's parent: the smallest outline around it.
    let mut parent = Vec::with_capacity(rings.len());
    for i in 0..rings.len() {
        let mut around = Vec::new();
        for j in (0..rings.len()).filter(|&j| j != i && areas[j].abs() > areas[i].abs()) {
            if within(i, j)? {
                around.push(j);
            }
        }
        parent.push(around.into_iter().min_by(|&a, &b| areas[a].abs().total_cmp(&areas[b].abs())));
    }
    // The winding inside each outline, outside the ones within it.
    fn winding(i: usize, parent: &[Option<usize>], areas: &[f64]) -> i32 {
        areas[i].signum() as i32 + parent[i].map_or(0, |p| winding(p, parent, areas))
    }
    let filled = |i: Option<usize>| i.is_some_and(|i| winding(i, &parent, &areas) != 0);
    Some(loops.into_iter().enumerate().filter(|&(i, _)| filled(Some(i)) != filled(parent[i])).map(|(_, l)| l).collect())
}

/// A glyph's closed outlines in font units.
#[derive(Default)]
struct Outline {
    loops: Vec<Vec<DrawingSegment>>,
    current: Vec<DrawingSegment>,
    start: [f64; 2],
    at: [f64; 2],
}

impl Outline {
    fn close_loop(&mut self) {
        if self.at != self.start {
            self.current.push(DrawingSegment::Line { a: self.at, b: self.start });
        }
        if !self.current.is_empty() {
            self.loops.push(std::mem::take(&mut self.current));
        }
        self.at = self.start;
    }
}

impl OutlineBuilder for Outline {
    fn move_to(&mut self, x: f32, y: f32) {
        self.close_loop();
        self.start = [f64::from(x), f64::from(y)];
        self.at = self.start;
    }
    fn line_to(&mut self, x: f32, y: f32) {
        let b = [f64::from(x), f64::from(y)];
        if b != self.at {
            self.current.push(DrawingSegment::Line { a: self.at, b });
            self.at = b;
        }
    }
    fn quad_to(&mut self, x1: f32, y1: f32, x: f32, y: f32) {
        let (a, q, b) = (self.at, [f64::from(x1), f64::from(y1)], [f64::from(x), f64::from(y)]);
        let lift = |p: [f64; 2]| [p[0] + 2.0 / 3.0 * (q[0] - p[0]), p[1] + 2.0 / 3.0 * (q[1] - p[1])];
        self.current.push(DrawingSegment::Cubic { p: [a, lift(a), lift(b), b] });
        self.at = b;
    }
    fn curve_to(&mut self, x1: f32, y1: f32, x2: f32, y2: f32, x: f32, y: f32) {
        let b = [f64::from(x), f64::from(y)];
        self.current.push(DrawingSegment::Cubic { p: [self.at, [f64::from(x1), f64::from(y1)], [f64::from(x2), f64::from(y2)], b] });
        self.at = b;
    }
    fn close(&mut self) {
        self.close_loop();
    }
}

/// The glyphs after the substitutions the font makes by default for the
/// script (its default language; the default script when it has none for
/// it): the features `ccmp`, `locl` and `rlig`, and on a line (`along`)
/// `rclt`, `calt`, `clig` and `liga`, their lookups in order, each over the
/// whole line. Single,
/// multiple and ligature substitutions are made; a substitution by context
/// whose context is met is refused by name. Each glyph keeps the first
/// character it was made from.
fn substituted(face: &Face, script: Tag, mut line: Vec<(GlyphId, char)>, along: bool) -> Result<Vec<(GlyphId, char)>, String> {
    let Some(gsub) = face.tables().gsub else { return Ok(line) };
    let Some(language) = [script, Tag::from_bytes(b"DFLT")].into_iter().find_map(|tag| gsub.scripts.find(tag).and_then(|s| s.default_language)) else {
        return Ok(line);
    };
    let on = [b"ccmp", b"locl", b"rlig", b"rclt", b"calt", b"clig", b"liga"].map(|t| Tag::from_bytes(t));
    let on = if along { &on[..] } else { &on[..3] };
    let mut indices: Vec<u16> = language
        .feature_indices
        .into_iter()
        .filter_map(|i| gsub.features.get(i))
        .filter(|f| on.contains(&f.tag))
        .flat_map(|f| f.lookup_indices.into_iter())
        .collect();
    indices.sort_unstable();
    indices.dedup();
    for lookup in indices.into_iter().filter_map(|i| gsub.lookups.get(i)) {
        let subtables: Vec<SubstitutionSubtable> = (0..lookup.subtables.len()).filter_map(|k| lookup.subtables.get(k)).collect();
        let mut i = 0;
        while i < line.len() {
            let g = line[i].0;
            let mut step = 1;
            for sub in &subtables {
                if !sub.coverage().contains(g) {
                    continue;
                }
                let index = sub.coverage().get(g).unwrap_or(0);
                match sub {
                    SubstitutionSubtable::Single(SingleSubstitution::Format1 { delta, .. }) => line[i].0 = GlyphId(g.0.wrapping_add(*delta as u16)),
                    SubstitutionSubtable::Single(SingleSubstitution::Format2 { substitutes, .. }) => {
                        let Some(to) = substitutes.get(index) else { continue };
                        line[i].0 = to;
                    }
                    SubstitutionSubtable::Multiple(m) => {
                        let Some(sequence) = m.sequences.get(index) else { continue };
                        let c = line[i].1;
                        let made: Vec<(GlyphId, char)> = sequence.substitutes.into_iter().map(|to| (to, c)).collect();
                        step = made.len();
                        line.splice(i..=i, made);
                    }
                    SubstitutionSubtable::Ligature(l) => {
                        let Some(set) = l.ligature_sets.get(index) else { continue };
                        let Some(ligature) = set.into_iter().find(|lig| {
                            let parts = lig.components.len() as usize;
                            i + parts < line.len() && lig.components.into_iter().zip(&line[i + 1..]).all(|(want, &(have, _))| want == have)
                        }) else {
                            continue;
                        };
                        line[i].0 = ligature.glyph;
                        line.drain(i + 1..=i + ligature.components.len() as usize);
                    }
                    // Not made by default.
                    SubstitutionSubtable::Alternate(_) => continue,
                    SubstitutionSubtable::Context(_) | SubstitutionSubtable::ChainContext(_) | SubstitutionSubtable::ReverseChainSingle(_) => {
                        if !in_context(sub, &line, i) {
                            continue;
                        }
                        return Err(format!("the font changes '{}' by the letters around it (a substitution by context), which is not read yet", line[i].1));
                    }
                }
                break;
            }
            i += step;
        }
    }
    Ok(line)
}

/// Whether a substitution by context finds its context at `i`, and would
/// change something there.
fn in_context(sub: &SubstitutionSubtable, line: &[(GlyphId, char)], i: usize) -> bool {
    let at = |k: usize| line.get(k).map(|&(g, _)| g);
    // The glyphs before `i` nearest first, and from `i` on.
    let before = |n: usize| (0..n).map(|k| i.checked_sub(k + 1).and_then(at)).collect::<Option<Vec<GlyphId>>>();
    let from = |start: usize, n: usize| (0..n).map(|k| at(start + k)).collect::<Option<Vec<GlyphId>>>();
    let g = line[i].0;
    match sub {
        SubstitutionSubtable::Context(ContextLookup::Format1 { coverage, sets }) => coverage.get(g).and_then(|k| sets.get(k)).is_some_and(|set| {
            set.into_iter().any(|rule| !rule.lookups.is_empty() && from(i + 1, rule.input.len() as usize).is_some_and(|next| rule.input.into_iter().zip(next).all(|(want, have)| want == have.0)))
        }),
        SubstitutionSubtable::Context(ContextLookup::Format2 { classes, sets, .. }) => sets.get(classes.get(g)).is_some_and(|set| {
            set.into_iter().any(|rule| {
                !rule.lookups.is_empty() && from(i + 1, rule.input.len() as usize).is_some_and(|next| rule.input.into_iter().zip(next).all(|(want, have)| want == classes.get(have)))
            })
        }),
        SubstitutionSubtable::Context(ContextLookup::Format3 { coverages, lookups, .. }) => {
            !lookups.is_empty() && from(i, coverages.len() as usize).is_some_and(|run| coverages.into_iter().zip(run).all(|(c, have)| c.contains(have)))
        }
        SubstitutionSubtable::ChainContext(ChainedContextLookup::Format1 { coverage, sets }) => coverage.get(g).and_then(|k| sets.get(k)).is_some_and(|set| {
            set.into_iter().any(|rule| {
                let n = rule.input.len() as usize;
                !rule.lookups.is_empty()
                    && from(i + 1, n).is_some_and(|next| rule.input.into_iter().zip(next).all(|(want, have)| want == have.0))
                    && before(rule.backtrack.len() as usize).is_some_and(|back| rule.backtrack.into_iter().zip(back).all(|(want, have)| want == have.0))
                    && from(i + 1 + n, rule.lookahead.len() as usize).is_some_and(|ahead| rule.lookahead.into_iter().zip(ahead).all(|(want, have)| want == have.0))
            })
        }),
        SubstitutionSubtable::ChainContext(ChainedContextLookup::Format2 { backtrack_classes, input_classes, lookahead_classes, sets, .. }) => {
            sets.get(input_classes.get(g)).is_some_and(|set| {
                set.into_iter().any(|rule| {
                    let n = rule.input.len() as usize;
                    !rule.lookups.is_empty()
                        && from(i + 1, n).is_some_and(|next| rule.input.into_iter().zip(next).all(|(want, have)| want == input_classes.get(have)))
                        && before(rule.backtrack.len() as usize).is_some_and(|back| rule.backtrack.into_iter().zip(back).all(|(want, have)| want == backtrack_classes.get(have)))
                        && from(i + 1 + n, rule.lookahead.len() as usize).is_some_and(|ahead| rule.lookahead.into_iter().zip(ahead).all(|(want, have)| want == lookahead_classes.get(have)))
                })
            })
        }
        SubstitutionSubtable::ChainContext(ChainedContextLookup::Format3 { backtrack_coverages, input_coverages, lookahead_coverages, lookups, .. }) => {
            let n = input_coverages.len() as usize;
            !lookups.is_empty()
                && from(i, n).is_some_and(|run| input_coverages.into_iter().zip(run).all(|(c, have)| c.contains(have)))
                && before(backtrack_coverages.len() as usize).is_some_and(|back| backtrack_coverages.into_iter().zip(back).all(|(c, have)| c.contains(have)))
                && from(i + n, lookahead_coverages.len() as usize).is_some_and(|ahead| lookahead_coverages.into_iter().zip(ahead).all(|(c, have)| c.contains(have)))
        }
        SubstitutionSubtable::ReverseChainSingle(r) => {
            before(r.backtrack_coverages.len() as usize).is_some_and(|back| r.backtrack_coverages.into_iter().zip(back).all(|(c, have)| c.contains(have)))
                && from(i + 1, r.lookahead_coverages.len() as usize).is_some_and(|ahead| r.lookahead_coverages.into_iter().zip(ahead).all(|(c, have)| c.contains(have)))
        }
        _ => false,
    }
}

/// The font's pair kerning: the pair lookups of the `kern` feature its
/// positioning table names for the script (its default language; the
/// default script when the font has none for it), else its old horizontal
/// kerning table.
struct Kerning<'a> {
    face: &'a Face<'a>,
    /// Each lookup's pair subtables, the lookups in order.
    lookups: Option<Vec<Vec<PairAdjustment<'a>>>>,
}

impl<'a> Kerning<'a> {
    fn of(face: &'a Face<'a>, script: Tag) -> Self {
        let lookups = face.tables().gpos.and_then(|gpos| {
            let language = [script, Tag::from_bytes(b"DFLT")].into_iter().find_map(|tag| gpos.scripts.find(tag).and_then(|s| s.default_language))?;
            let kern = Tag::from_bytes(b"kern");
            let mut indices: Vec<u16> = language
                .feature_indices
                .into_iter()
                .filter_map(|i| gpos.features.get(i))
                .filter(|f| f.tag == kern)
                .flat_map(|f| f.lookup_indices.into_iter())
                .collect();
            if indices.is_empty() {
                return None;
            }
            indices.sort_unstable();
            indices.dedup();
            Some(
                indices
                    .into_iter()
                    .filter_map(|i| gpos.lookups.get(i))
                    .map(|lookup| {
                        (0..lookup.subtables.len())
                            .filter_map(|k| match lookup.subtables.get::<PositioningSubtable>(k) {
                                Some(PositioningSubtable::Pair(pair)) => Some(pair),
                                _ => None,
                            })
                            .collect()
                    })
                    .collect(),
            )
        });
        Kerning { face, lookups }
    }

    /// The change to `left`'s advance when `right` follows it, in font units:
    /// each lookup in turn adds what its first subtable for the pair gives.
    fn between(&self, left: GlyphId, right: GlyphId) -> f64 {
        if let Some(lookups) = &self.lookups {
            return lookups
                .iter()
                .filter_map(|subtables| {
                    subtables.iter().find_map(|pair| {
                        let first = pair.coverage().get(left)?;
                        match pair {
                            PairAdjustment::Format1 { sets, .. } => sets.get(first).and_then(|set| set.get(right)),
                            PairAdjustment::Format2 { classes, matrix, .. } => matrix.get((classes.0.get(left), classes.1.get(right))),
                        }
                    })
                })
                .map(|(value, _)| f64::from(value.x_advance))
                .sum();
        }
        self.face
            .tables()
            .kern
            .and_then(|kern| kern.subtables.into_iter().filter(|s| s.horizontal && !s.variable && !s.has_cross_stream).find_map(|s| s.glyphs_kerning(left, right)))
            .map_or(0.0, f64::from)
    }
}

