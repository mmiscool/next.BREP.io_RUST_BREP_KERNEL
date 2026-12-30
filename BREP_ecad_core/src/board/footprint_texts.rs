//! A footprint's own texts and a placed part's other fields, as KiCad 9 and
//! 10 keep them: each one's words and where and how it is printed. A text
//! may stand for a field (`${REFERENCE}`, `${MPN}`); it is kept as written
//! and printed with the field in its place, the way KiCad prints it.
use super::Placement;
use super::field_text::FieldText;
use crate::Point;
use crate::graphic::GraphicLayer;
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// Documents in which a footprint keeps texts of its own, or a placement
/// fields besides its reference and value, are this version.
pub const FOOTPRINT_TEXTS_DOCUMENT_VERSION: u32 = 30;

/// Texts and fields a footprint or a placement may hold.
pub const MAX_TEXTS: usize = 10_000;

/// A text a footprint carries, KiCad's `fp_text user`: the words as written
/// and where and how they are printed, in the footprint's frame.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FootprintText {
    pub text: String,
    pub look: FieldText,
}

/// A placed part's field besides its reference and value (a datasheet, a
/// part number), as its footprint on the board keeps it: its name, what it
/// says, and where and how it is printed, if it is.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct PlacedField {
    pub name: String,
    pub value: String,
    pub look: FieldText,
}

/// Why a footprint text or field's look cannot be kept, if it cannot: it is
/// printed on a silkscreen, fabrication drawing or courtyard, in a size and
/// turn BREP's text takes.
pub fn look_problem(look: &FieldText) -> Option<&'static str> {
    if !matches!(
        look.layer,
        GraphicLayer::FrontSilk
            | GraphicLayer::BackSilk
            | GraphicLayer::FrontFab
            | GraphicLayer::BackFab
            | GraphicLayer::FrontCourtyard
            | GraphicLayer::BackCourtyard
    ) {
        return Some("is on a layer other than a silkscreen, fabrication drawing or courtyard");
    }
    look.size_problem()
}

/// The name KiCad gives `layer` when a text says `${LAYER}`.
fn layer_name(layer: GraphicLayer) -> &'static str {
    match layer {
        GraphicLayer::FrontSilk => "F.Silkscreen",
        GraphicLayer::BackSilk => "B.Silkscreen",
        GraphicLayer::FrontFab => "F.Fab",
        GraphicLayer::BackFab => "B.Fab",
        GraphicLayer::FrontCourtyard => "F.Courtyard",
        GraphicLayer::BackCourtyard => "B.Courtyard",
        GraphicLayer::FrontPaste | GraphicLayer::BackPaste | GraphicLayer::FrontMask | GraphicLayer::BackMask | GraphicLayer::FrontCopper | GraphicLayer::BackCopper => layer.name(),
    }
}

/// `text` with each `${NAME}` that `resolve` knows put in its place; any
/// other is left as written, as KiCad prints a variable it cannot resolve.
pub fn expand(text: &str, mut resolve: impl FnMut(&str) -> Option<String>) -> String {
    let mut out = String::with_capacity(text.len());
    let mut rest = text;
    while let Some(start) = rest.find("${") {
        out.push_str(&rest[..start]);
        let after = &rest[start + 2..];
        match after.find('}') {
            Some(end) => {
                let name = &after[..end];
                match resolve(name) {
                    Some(value) => out.push_str(&value),
                    None => {
                        out.push_str("${");
                        out.push_str(name);
                        out.push('}');
                    }
                }
                rest = &after[end + 1..];
            }
            None => {
                out.push_str(&rest[start..]);
                rest = "";
            }
        }
    }
    out.push_str(rest);
    out
}

/// Whether a part with fields `fields` resolves the variable `name`, as
/// [`Placement::variable`] does.
pub fn resolves(name: &str, fields: &[PlacedField]) -> bool {
    matches!(
        name,
        "REFERENCE" | "Reference" | "VALUE" | "Value" | "FOOTPRINT_NAME" | "FOOTPRINT_LIBRARY" | "LAYER" | "Datasheet" | "Description"
    ) || fields.iter().any(|f| f.name == name)
}

/// The variables in `text` that a placement cannot resolve, as written
/// (`${TITLE}`), each once.
pub fn unresolved(text: &str, known: impl Fn(&str) -> bool) -> BTreeSet<String> {
    let mut out = BTreeSet::new();
    expand(text, |name| {
        if !known(name) {
            out.insert(format!("${{{name}}}"));
        }
        None
    });
    out
}

impl FootprintText {
    /// The text as written, drawn in its footprint's own frame, as the
    /// footprint editor shows it: its layer, pen and centre lines.
    pub fn ink_as_written(&self, unsupported: &mut BTreeSet<char>) -> Option<(GraphicLayer, i32, Vec<Vec<Point>>)> {
        let origin = Placement {
            component: uuid::Uuid::nil(),
            footprint: super::Footprint::default(),
            at: Point::default(),
            rotation: 0,
            bottom: false,
            reference_text: None,
            value_text: None,
            fields: vec![],
        };
        origin.field_ink(self.look, &self.text, unsupported)
    }
}

/// A text printed on this placement: what it is called in a finding, its
/// board layer, its pen and its centre lines on the board.
pub type TextInk = (String, GraphicLayer, i32, Vec<Vec<Point>>);

impl Placement {
    /// What the variable `name` says on this part, reference `reference`
    /// and value `value`, in a text on footprint layer `layer`: the names
    /// KiCad resolves from the part itself (its reference, value, footprint
    /// name and library, the text's layer) and its fields by their exact
    /// name. KiCad's every footprint has a datasheet and a description,
    /// empty when the placement keeps none.
    pub fn variable(&self, name: &str, reference: &str, value: &str, layer: GraphicLayer) -> Option<String> {
        let (library, footprint) = self.footprint.name.split_once(':').unwrap_or(("", &self.footprint.name));
        let layer = if self.bottom { layer.flipped() } else { layer };
        Some(match name {
            "REFERENCE" | "Reference" => reference.to_owned(),
            "VALUE" | "Value" => value.to_owned(),
            "FOOTPRINT_NAME" => footprint.to_owned(),
            "FOOTPRINT_LIBRARY" => library.to_owned(),
            "LAYER" => layer_name(layer).to_owned(),
            _ => match self.fields.iter().find(|f| f.name == name) {
                Some(field) => field.value.clone(),
                None if matches!(name, "Datasheet" | "Description") => String::new(),
                None => return None,
            },
        })
    }
    /// `text` on footprint layer `layer` as printed on this part.
    pub fn shown_text(&self, text: &str, reference: &str, value: &str, layer: GraphicLayer) -> String {
        expand(text, |name| self.variable(name, reference, value, layer))
    }
    /// The footprint's own texts and the fields the placement shows, each
    /// as printed on the part with reference `reference` and value `value`:
    /// what it is called, its board layer, pen and centre lines. Hidden ones
    /// and ones that print nothing are left out.
    pub fn text_inks(&self, reference: &str, value: &str, unsupported: &mut BTreeSet<char>) -> Vec<TextInk> {
        let texts = self.footprint.texts.iter().map(|t| (format!("text \"{}\"", t.text), &t.text, t.look));
        let fields = self.fields.iter().map(|f| (format!("{} field", f.name), &f.value, f.look));
        texts
            .chain(fields)
            .filter_map(|(name, text, look)| {
                let shown = self.shown_text(text, reference, value, look.layer);
                if shown.trim().is_empty() {
                    return None;
                }
                let (layer, width, strokes) = self.field_ink(look, &shown, unsupported)?;
                Some((name, layer, width, strokes))
            })
            .collect()
    }
}
