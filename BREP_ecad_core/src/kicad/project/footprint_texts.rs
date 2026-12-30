//! A footprint's own texts (`fp_text user`) and, on the board, its fields
//! besides Reference and Value, read as KiCad 9 and 10 write them: the words
//! as written and where and how each is printed. A text standing for a
//! variable BREP does not resolve is printed as written, and named.
use super::super::{Expr, FootprintFrame};
use super::field_text::{self, Warnings};
use crate::board::footprint_texts::{FootprintText, PlacedField, look_problem, resolves, unresolved};
use crate::graphic::{GraphicLayer, MaskOpening};

/// The user texts of footprint `node`, of part `reference` placed in
/// `frame`. A text on a layer BREP does not draw (copper, a user layer) is
/// not carried, and named.
pub(in crate::kicad) fn texts(node: &Expr, frame: FootprintFrame, reference: &str, warnings: &mut Warnings) -> Result<Vec<FootprintText>, String> {
    let mut out = vec![];
    for item in node.list().iter().skip(2).filter(|e| e.head() == "fp_text" && e.arg(1) == "user") {
        let layer = item.child("layer").map_or("", |l| l.arg(1));
        if GraphicLayer::from_name(layer).is_none_or(GraphicLayer::is_film) {
            warnings.note("Footprint text on a layer other than a silkscreen, fabrication drawing or courtyard is not carried", reference);
            continue;
        }
        let look = field_text::look(item, frame, "Footprint", true, reference, warnings)?;
        let text = item.arg(2).to_owned();
        if let Some(problem) = look_problem(&look) {
            return Err(format!("{reference}: the footprint text \"{text}\" {problem}"));
        }
        out.push(FootprintText { text, look });
    }
    Ok(out)
}

/// The fields of board footprint `node` besides Reference and Value, of
/// part `reference` placed in `frame`. The footprint's own name is its name,
/// and a field that says nothing prints nothing, so neither is kept as a
/// field, unless one of the footprint's texts stands for it.
pub(super) fn fields(node: &Expr, frame: FootprintFrame, texts: &[FootprintText], reference: &str, warnings: &mut Warnings) -> Result<Vec<PlacedField>, String> {
    let named = |name: &str| texts.iter().any(|t| t.text.contains(&format!("${{{name}}}")));
    let mut out = vec![];
    for item in node.list().iter().skip(2).filter(|e| e.head() == "property") {
        let (name, value) = (item.arg(1), item.arg(2));
        match name {
            "Reference" | "Value" => continue,
            // KiCad's copy of the symbol's footprint filters: no text, so it
            // has no position. The symbol keeps the filters.
            "ki_fp_filters" => continue,
            "Footprint" if value == node.arg(1) => continue,
            _ if (value.trim().is_empty() || value == "~") && !named(name) => continue,
            _ => {}
        }
        let look = field_text::look(item, frame, &format!("{name} field"), true, reference, warnings)?;
        if let Some(problem) = look_problem(&look) {
            return Err(format!("{reference}: the {name} field {problem}"));
        }
        out.push(PlacedField { name: name.to_owned(), value: value.to_owned(), look });
    }
    Ok(out)
}

/// The layers a drawing names: one, or several.
fn layers_of(item: &Expr) -> Vec<&str> {
    match (item.child("layer"), item.child("layers")) {
        (Some(layer), _) => vec![layer.arg(1)],
        (None, Some(layers)) => layers.list().iter().skip(1).map(Expr::atom).collect(),
        (None, None) => vec![],
    }
}

/// The layer a footprint's line or shape is carried on, and the mask opened
/// over it: copper drawn with its mask open names the copper and the mask of
/// one side. None when it is left out ([`note_drawings_left_out`]).
pub(in crate::kicad) fn drawn_on(item: &Expr) -> Option<(GraphicLayer, Option<MaskOpening>)> {
    let named: Option<Vec<GraphicLayer>> = layers_of(item).into_iter().map(GraphicLayer::from_name).collect();
    let (layer, mask) = match named?[..] {
        [layer] => (layer, None),
        [a, b] => {
            let (copper, mask) = if a.is_copper() { (a, b) } else { (b, a) };
            let opened = if copper.front() { GraphicLayer::FrontMask } else { GraphicLayer::BackMask };
            if !copper.is_copper() || mask != opened {
                return None;
            }
            let margin = item.child("solder_mask_margin").and_then(|m| m.number(1).ok());
            (copper, Some(MaskOpening { margin: margin.map(|m| (m * 1000.).round() as i32) }))
        }
        _ => return None,
    };
    Some((layer, mask))
}

/// Name what the footprint `node` draws that the import leaves out, by layer:
/// lines, shapes and arcs on any layer but a silkscreen, fabrication drawing,
/// courtyard, paste, mask or outer copper, and every item of a kind it does
/// not read.
pub(in crate::kicad) fn note_drawings_left_out(node: &Expr, reference: &str, warnings: &mut Warnings) {
    for item in node.list().iter().skip(2) {
        let kind = match item.head() {
            "fp_line" | "fp_rect" | "fp_circle" | "fp_arc" | "fp_poly" => "drawings",
            "fp_text_box" => "text boxes",
            "fp_curve" => "curves",
            "zone" => "zones and keepouts",
            "dimension" => "dimensions",
            "image" => "images",
            "table" => "tables",
            "barcode" => "barcodes",
            _ => continue,
        };
        if kind == "drawings" && drawn_on(item).is_some() {
            continue;
        }
        let layers = layers_of(item);
        let made = kind == "zones and keepouts"
            || layers.iter().any(|l| *l == "Edge.Cuts" || l.ends_with(".Cu"));
        let on = if layers.is_empty() { "no layer".to_owned() } else { layers.join(" and ") };
        let without = if made { "the films, the rule check and an exported project are" } else { "an exported project is" };
        warnings.note(format!("Footprint {kind} on {on} are left out, so {without} without them"), reference);
    }
}

/// Name each variable in the texts and fields of part `reference` that BREP
/// prints as written where KiCad may resolve it: from the project, the
/// board or another part.
pub(super) fn note_unresolved(texts: &[FootprintText], fields: &[PlacedField], reference: &str, warnings: &mut Warnings) {
    let words = texts.iter().map(|t| t.text.as_str()).chain(fields.iter().map(|f| f.value.as_str()));
    for variable in words.flat_map(|w| unresolved(w, |name| resolves(name, fields))) {
        warnings.note(
            format!("Footprint text variable {variable} is printed as written, where KiCad may resolve it from the project, the board or another part"),
            reference,
        );
    }
}
