//! A board footprint's Reference field as the placement's reference text:
//! its point, turn, layer, size, pen, justification and whether it is shown
//! or turned upside down, as KiCad 9 and 10 write and draw it. What BREP's
//! text cannot carry is named, part by part.
use super::super::{Expr, FootprintFrame, hidden};
use super::{um, xy};
use crate::board::reference::{Justify, ReferenceText};
use crate::graphic::{GraphicLayer, normal_angle};
use std::collections::{BTreeMap, BTreeSet};

/// Parts whose footprint text is not kept exactly, by what is not kept.
#[derive(Default)]
pub(super) struct Warnings(BTreeMap<String, BTreeSet<String>>);

impl Warnings {
    pub(super) fn note(&mut self, what: impl Into<String>, reference: &str) {
        self.0.entry(what.into()).or_default().insert(reference.to_owned());
    }
    pub(super) fn into_warnings(self) -> Vec<String> {
        self.0
            .into_iter()
            .map(|(what, parts)| format!("{what}: {}", parts.into_iter().collect::<Vec<_>>().join(", ")))
            .collect()
    }
}

/// The reference text of the footprint `node` placed in `frame`.
pub(super) fn read(node: &Expr, frame: FootprintFrame, reference: &str, warnings: &mut Warnings) -> Result<ReferenceText, String> {
    let property = node
        .list()
        .iter()
        .find(|e| e.head() == "property" && e.arg(1) == "Reference")
        .ok_or_else(|| format!("{reference}: the footprint has no Reference property"))?;
    let at = property.required("at")?;
    // The point is in the placed, unturned footprint's frame and the angle
    // on the board, as for the footprint's own text.
    let file_angle = at.number(3).unwrap_or(0.);
    if file_angle.fract() != 0. {
        warnings.note("Reference text turned to the nearest whole degree", reference);
    }
    let degrees = file_angle.round() as i64 - frame.board_angle.round() as i64;
    let angle = normal_angle(if frame.bottom { -degrees } else { degrees });
    let named = property.child("layer").map(|l| l.arg(1));
    let layer = match named.and_then(GraphicLayer::from_name) {
        Some(layer @ (GraphicLayer::FrontSilk | GraphicLayer::BackSilk | GraphicLayer::FrontFab | GraphicLayer::BackFab)) => layer,
        _ if named.is_none() => GraphicLayer::FrontFab,
        _ => {
            let name = named.unwrap_or_default();
            warnings.note("Reference text on a layer other than a silkscreen or fabrication drawing is kept on its side's fabrication drawing", reference);
            if name.starts_with("B.") { GraphicLayer::BackFab } else { GraphicLayer::FrontFab }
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
                warnings.note("Reference text with letters wider or narrower than tall is drawn at its height", reference);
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
        warnings.note("Reference text in a bold, italic, named or coloured font is drawn in BREP's stroke font", reference);
    }
    let mut justify = Justify::Centre;
    let mut mirror = false;
    if let Some(justified) = effects.and_then(|e| e.child("justify")) {
        for word in justified.list().iter().skip(1).map(|e| e.atom()) {
            match word {
                "left" => justify = Justify::Left,
                "right" => justify = Justify::Right,
                "mirror" => mirror = true,
                "top" | "bottom" => warnings.note("Reference text justified to its top or bottom is centred on its point", reference),
                _ => {}
            }
        }
    }
    // KiCad writes knockout beside the layer's name, `(layer "F.SilkS" knockout)`.
    let knockout = property.child("layer").is_some_and(|l| l.list().iter().skip(2).any(|e| e.atom() == "knockout"));
    if knockout || property.child("knockout").is_some() || effects.and_then(|e| e.child("knockout")).is_some() {
        warnings.note("Reference text knocked out of the silkscreen is drawn as plain text", reference);
    }
    let unlocked = property.child("unlocked").is_some_and(|u| u.arg(1) != "no");
    let text = ReferenceText {
        at: frame.point(xy(at)?),
        angle,
        layer: frame.graphic_layer(layer),
        height: height.clamp(100, 100_000),
        width: width.clamp(1, height.clamp(100, 100_000)),
        justify,
        hidden: hidden(property).unwrap_or(false) || effects.and_then(hidden).unwrap_or(false),
        unlocked,
        mirrored: mirror != frame.bottom,
    };
    match text.problem() {
        None => Ok(text),
        Some(problem) => Err(format!("{reference}: the reference text {problem}")),
    }
}
