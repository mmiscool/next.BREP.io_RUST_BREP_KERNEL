//! A KiCad page's free text and polylines read as notes ([`crate::note`]).
//! What a note carries is read; what it cannot carry is refused by name, and
//! what makes no difference to the drawing is named in one warning.

use super::super::Expr;
use super::{um, xy};
use crate::note::{Colour, Horizontal, LineNote, LineStyle, Note, TextNote, Vertical};
use crate::Uuid;
use std::collections::BTreeSet;

/// What the notes of an import leave behind, named once each in a warning.
#[derive(Default)]
pub(super) struct NoteWarnings {
    /// Texts holding a KiCad text variable, kept as written.
    variables: BTreeSet<String>,
    /// Texts marked excluded from simulation.
    excluded: BTreeSet<String>,
    /// Font settings drawn in BREP's own font: face, stroke thickness and
    /// line spacing.
    font: BTreeSet<String>,
    /// Texts with nothing in them, which KiCad keeps and draws as nothing.
    empty: usize,
    /// Shapes drawn without their fill, and texts without their link.
    fills: usize,
    links: BTreeSet<String>,
}

impl NoteWarnings {
    pub(super) fn into_warnings(self) -> Vec<String> {
        let list = |set: BTreeSet<String>| set.into_iter().map(|t| format!("'{t}'")).collect::<Vec<_>>().join(", ");
        let mut warnings = Vec::new();
        if !self.variables.is_empty() {
            warnings.push(format!(
                "KiCad text notes holding text variables are kept as written, not resolved: {}",
                list(self.variables)
            ));
        }
        if !self.excluded.is_empty() {
            warnings.push(format!(
                "KiCad text notes marked excluded from simulation are drawn as notes; a note takes no part in simulation: {}",
                list(self.excluded)
            ));
        }
        if !self.font.is_empty() {
            warnings.push(format!(
                "KiCad text notes with their own font face, stroke thickness or line spacing are drawn in BREP's font: {}",
                list(self.font)
            ));
        }
        if self.empty > 0 {
            warnings.push(format!(
                "{} KiCad text notes hold no text and are left out (KiCad draws nothing for them)",
                self.empty
            ));
        }
        if self.fills > 0 {
            warnings.push(format!(
                "{} KiCad schematic lines or rectangles are drawn without their fill, and an exported project is without it",
                self.fills
            ));
        }
        if !self.links.is_empty() {
            warnings.push(format!(
                "KiCad text notes are kept without their hyperlink, and an exported project is without it: {}",
                list(self.links)
            ));
        }
        warnings
    }
}

/// A short name for a text in a message: its first line, cut at 40 characters.
fn short(text: &str) -> String {
    let line = text.lines().next().unwrap_or("");
    let mut name: String = line.chars().take(40).collect();
    if name.len() < line.len() || text.lines().nth(1).is_some() {
        name.push('…');
    }
    name
}

/// A yes/no flag written as `(bold yes)`, or as the bare atom `bold`.
fn flag(list: &Expr, key: &str) -> Result<bool, String> {
    if list.list().iter().any(|item| item.atom() == key) {
        return Ok(true);
    }
    match list.child(key).map(|item| item.arg(1)) {
        None => Ok(false),
        Some("yes") => Ok(true),
        Some("no") => Ok(false),
        Some(other) => Err(format!("KiCad {key} '{other}' is neither yes nor no")),
    }
}

/// A colour, or `None` for KiCad's "the default" (absent, or all zero).
fn colour(item: Option<&Expr>) -> Result<Option<Colour>, String> {
    let Some(item) = item else {
        return Ok(None);
    };
    let channel = |n: usize| -> Result<u8, String> {
        let value = item.number(n)?;
        if !(0. ..=255.).contains(&value) || value.fract() != 0. {
            return Err(format!("KiCad colour channel {value} is not from 0 to 255"));
        }
        Ok(value as u8)
    };
    let alpha = item.number(4)?;
    if !(0. ..=1.).contains(&alpha) {
        return Err(format!("KiCad colour opacity {alpha} is not from 0 to 1"));
    }
    let colour = Colour {
        red: channel(1)?,
        green: channel(2)?,
        blue: channel(3)?,
        alpha: (alpha * 1000.).round() as u16,
    };
    Ok((colour != Colour { red: 0, green: 0, blue: 0, alpha: 0 }).then_some(colour))
}

/// A sheet `(text ...)`.
/// A KiCad text note, or none for one that holds no text (counted).
pub(super) fn text(item: &Expr, warnings: &mut NoteWarnings) -> Result<Option<Note>, String> {
    let text = item.arg(1).to_owned();
    if text.trim().is_empty() {
        warnings.empty += 1;
        return Ok(None);
    }
    let at = item.required("at")?;
    let angle = at.list().get(3).map_or(Ok(0.), |_| at.number(3))?;
    if ![0., 90., 180., 270.].contains(&angle) {
        return Err(format!("KiCad text turned {angle} degrees; a text note is turned 0, 90, 180 or 270"));
    }
    // KiCad keeps sheet text upright: it draws 180 as 0 and 270 as 90.
    let angle = angle % 180.;
    if flag(item, "exclude_from_sim")? {
        warnings.excluded.insert(short(&text));
    }
    if text.contains("${") {
        warnings.variables.insert(short(&text));
    }
    for child in item.list().iter().skip(2) {
        match child.head() {
            "at" | "effects" | "uuid" | "exclude_from_sim" | "fields_autoplaced" => {}
            _ => return Err(format!("KiCad text '{}' has an unsupported '{}'", short(&text), child.head())),
        }
    }
    let effects = item.required("effects")?;
    let font = effects.required("font")?;
    let size = font.required("size")?;
    let (height, width) = (um(size.number(1)?), um(size.number(2)?));
    if font.child("face").is_some() || font.child("thickness").is_some() || font.child("line_spacing").is_some() {
        warnings.font.insert(short(&text));
    }
    for setting in font.list().iter().skip(1) {
        match (setting.head(), setting.atom()) {
            ("face" | "size" | "thickness" | "line_spacing" | "bold" | "italic" | "color", _) => {}
            (_, "bold" | "italic") => {}
            (other, _) => return Err(format!("KiCad text '{}' has an unsupported font setting '{other}'", short(&text))),
        }
    }
    let (mut horizontal, mut vertical) = (Horizontal::Center, Vertical::Center);
    for setting in effects.list().iter().skip(1) {
        // `hide` alone is an atom; `(hide yes)` and `(hide no)` are lists.
        if setting.atom() == "hide" || (setting.head() == "hide" && setting.arg(1) != "no") {
            return Err(format!("KiCad text '{}' is hidden; a note is always drawn", short(&text)));
        }
        match setting.head() {
            "font" | "hide" => {}
            "justify" => {
                for word in setting.list().iter().skip(1) {
                    match word.atom() {
                        "left" => horizontal = Horizontal::Left,
                        "right" => horizontal = Horizontal::Right,
                        "top" => vertical = Vertical::Top,
                        "bottom" => vertical = Vertical::Bottom,
                        other => {
                            return Err(format!("KiCad text '{}' justified '{other}'; a text note is not mirrored", short(&text)));
                        }
                    }
                }
            }
            "href" => {
                warnings.links.insert(short(&text));
            }
            other => return Err(format!("KiCad text '{}' has an unsupported effect '{other}'", short(&text))),
        }
    }
    Ok(Some(Note::Text(TextNote {
        id: Uuid::new_v4(),
        at: xy(at)?,
        text,
        height,
        width,
        angle: angle as i32,
        horizontal,
        vertical,
        bold: flag(font, "bold")?,
        italic: flag(font, "italic")?,
        colour: colour(font.child("color"))?,
    })))
}

/// A sheet `(polyline ...)`.
pub(super) fn polyline(item: &Expr, warnings: &mut NoteWarnings) -> Result<Note, String> {
    for child in item.list().iter().skip(1) {
        match child.head() {
            "pts" | "stroke" | "fill" | "uuid" => {}
            other => return Err(format!("KiCad polyline has an unsupported '{other}'")),
        }
    }
    note_fill(item, warnings);
    let points = item
        .required("pts")?
        .list()
        .iter()
        .skip(1)
        .map(|point| match point.head() {
            "xy" => xy(point),
            other => Err(format!("KiCad polyline point '{other}' is not an xy point")),
        })
        .collect::<Result<Vec<_>, _>>()?;
    line_note(item, points)
}

/// A sheet `(rectangle ...)`, drawn as its four sides.
pub(super) fn rectangle(item: &Expr, warnings: &mut NoteWarnings) -> Result<Note, String> {
    for child in item.list().iter().skip(1) {
        match child.head() {
            "start" | "end" | "stroke" | "fill" | "uuid" => {}
            other => return Err(format!("KiCad rectangle has an unsupported '{other}'")),
        }
    }
    note_fill(item, warnings);
    let (a, b) = (xy(item.required("start")?)?, xy(item.required("end")?)?);
    line_note(item, vec![a, crate::Point::new(b.x, a.y), b, crate::Point::new(a.x, b.y), a])
}

fn note_fill(item: &Expr, warnings: &mut NoteWarnings) {
    let filled = item.child("fill").and_then(|fill| fill.child("type")).is_some_and(|kind| kind.arg(1) != "none");
    warnings.fills += usize::from(filled);
}

fn line_note(item: &Expr, points: Vec<crate::Point>) -> Result<Note, String> {
    let (mut width, mut style, mut line_colour) = (0, LineStyle::Default, None);
    if let Some(stroke) = item.child("stroke") {
        width = stroke.child("width").map_or(Ok(0.), |w| w.number(1)).map(um)?;
        style = match stroke.child("type").map_or("default", |t| t.arg(1)) {
            "default" => LineStyle::Default,
            "solid" => LineStyle::Solid,
            "dash" => LineStyle::Dash,
            "dot" => LineStyle::Dot,
            "dash_dot" => LineStyle::DashDot,
            "dash_dot_dot" => LineStyle::DashDotDot,
            other => return Err(format!("KiCad polyline stroke type '{other}' is not a line style")),
        };
        line_colour = colour(stroke.child("color"))?;
    }
    Ok(Note::Line(LineNote { id: Uuid::new_v4(), points, width, style, colour: line_colour }))
}
