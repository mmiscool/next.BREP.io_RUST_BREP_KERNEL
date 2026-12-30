//! A board footprint's Reference and Value fields as the placement's
//! reference and value text: each one's point, turn, layer, size, pen,
//! justification and whether it is shown or turned upside down, as KiCad 9
//! and 10 write and draw them. What BREP's text cannot carry is named, part
//! by part.
use super::super::{Expr, FootprintFrame, hidden};
use super::{um, xy};
use crate::Point;
use crate::board::field_text::{Justify, FieldText, Vertical};
use crate::graphic::{GraphicLayer, normal_angle};
use std::collections::{BTreeMap, BTreeSet};

/// Parts whose footprint text is not kept exactly, by what is not kept.
#[derive(Default)]
pub(in crate::kicad) struct Warnings(BTreeMap<String, BTreeSet<String>>);

impl Warnings {
    pub(in crate::kicad) fn note(&mut self, what: impl Into<String>, reference: &str) {
        self.0.entry(what.into()).or_default().insert(reference.to_owned());
    }
    pub(in crate::kicad) fn into_warnings(self) -> Vec<String> {
        self.0
            .into_iter()
            .map(|(what, parts)| format!("{what}: {}", parts.into_iter().collect::<Vec<_>>().join(", ")))
            .collect()
    }
}

/// The text of field `field` ("Reference" or "Value") of the footprint
/// `node` of part `reference` placed in `frame`; none when the footprint has
/// no such field.
pub(super) fn read(node: &Expr, frame: FootprintFrame, field: &str, reference: &str, warnings: &mut Warnings) -> Result<Option<FieldText>, String> {
    let Some(property) = node.list().iter().find(|e| e.head() == "property" && e.arg(1) == field) else {
        return Ok(None);
    };
    let text = look(property, frame, field, false, reference, warnings)?;
    match text.problem() {
        None => Ok(Some(text)),
        Some(problem) => Err(format!("{reference}: the {} text {problem}", field.to_lowercase())),
    }
}

/// Where and how the text `property` (a footprint's `property` or
/// `fp_text`), called `field` in a warning, is printed on part `reference`
/// placed in `frame`. A layer BREP's text is not printed on is its side's
/// fabrication drawing, but a courtyard is kept when `courtyard` says so.
pub(in crate::kicad) fn look(property: &Expr, frame: FootprintFrame, field: &str, courtyard: bool, reference: &str, warnings: &mut Warnings) -> Result<FieldText, String> {
    // KiCad takes a text with no position to be at its part's origin.
    let at = property.child("at");
    if at.is_none() {
        warnings.note(format!("{field} text has no position in the file and is placed at its part's origin, as KiCad places it"), reference);
    }
    // The point is in the placed, unturned footprint's frame and the angle
    // on the board, as for the footprint's own text.
    let file_angle = at.and_then(|at| at.number(3).ok()).unwrap_or(0.);
    if file_angle.fract() != 0. {
        warnings.note(format!("{field} text turned to the nearest whole degree"), reference);
    }
    let degrees = file_angle.round() as i64 - frame.board_angle.round() as i64;
    let angle = normal_angle(if frame.bottom { -degrees } else { degrees });
    let named = property.child("layer").map(|l| l.arg(1));
    let own_fab = frame.graphic_layer(GraphicLayer::FrontFab);
    let layer = match named.and_then(GraphicLayer::from_name) {
        Some(layer @ (GraphicLayer::FrontSilk | GraphicLayer::BackSilk | GraphicLayer::FrontFab | GraphicLayer::BackFab)) => layer,
        Some(layer @ (GraphicLayer::FrontCourtyard | GraphicLayer::BackCourtyard)) if courtyard => layer,
        _ if named.is_none() => own_fab,
        _ => {
            let name = named.unwrap_or_default();
            warnings.note(format!("{field} text on a layer other than a silkscreen or fabrication drawing is kept on its side's fabrication drawing"), reference);
            // A user or comments layer has no side: the text is on the part's.
            match name.split_once('.') {
                Some(("F", _)) => GraphicLayer::FrontFab,
                Some(("B", _)) => GraphicLayer::BackFab,
                _ => own_fab,
            }
        }
    };
    let effects = property.child("effects");
    let font = effects.and_then(|e| e.child("font"));
    let size = font.and_then(|f| f.child("size"));
    let height_and_width = size.map(|s| (s.number(1), s.number(2)));
    // KiCad writes the letters' height first, then their width.
    let height = match height_and_width {
        Some((Ok(h), Ok(w))) => {
            if w != h {
                warnings.note(format!("{field} text with letters wider or narrower than tall is drawn at its height"), reference);
            }
            um(h)
        }
        _ => 1000,
    };
    let width = font
        .and_then(|f| f.child("thickness"))
        .and_then(|t| t.number(1).ok())
        .filter(|t| *t > 0.)
        .map_or_else(|| frame.graphic_layer(layer).default_width(), um);
    if let Some(font) = font
        && font.list().iter().any(|e| matches!(e.atom(), "bold" | "italic") || matches!(e.head(), "bold" | "italic" | "face" | "color") && e.arg(1) != "no")
    {
        warnings.note(format!("{field} text in a bold, italic, named or coloured font is drawn in BREP's stroke font"), reference);
    }
    let mut justify = Justify::Centre;
    let mut vertical = Vertical::Centre;
    let mut mirror = false;
    if let Some(justified) = effects.and_then(|e| e.child("justify")) {
        for word in justified.list().iter().skip(1).map(|e| e.atom()) {
            match word {
                "left" => justify = Justify::Left,
                "right" => justify = Justify::Right,
                "mirror" => mirror = true,
                "top" => vertical = Vertical::Top,
                "bottom" => vertical = Vertical::Bottom,
                _ => {}
            }
        }
    }
    // KiCad writes knockout beside the layer's name, `(layer "F.SilkS" knockout)`.
    let knockout = property.child("layer").is_some_and(|l| l.list().iter().skip(2).any(|e| e.atom() == "knockout"));
    if knockout || property.child("knockout").is_some() || effects.and_then(|e| e.child("knockout")).is_some() {
        warnings.note(format!("{field} text knocked out of the silkscreen is drawn as plain text"), reference);
    }
    let unlocked = property.child("unlocked").is_some_and(|u| u.arg(1) != "no");
    Ok(FieldText {
        at: frame.point(at.map_or(Ok(Point::default()), xy)?),
        angle,
        layer: frame.graphic_layer(layer),
        height: height.clamp(100, 100_000),
        width: width.clamp(1, height.clamp(100, 100_000)),
        justify,
        vertical,
        hidden: hidden(property).unwrap_or(false) || effects.and_then(hidden).unwrap_or(false),
        unlocked,
        mirrored: mirror != frame.bottom,
    })
}
