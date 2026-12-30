//! Reading what a KiCad project says that changes nothing made or checked
//! ([`crate::board::kept`]), and naming it.

use super::super::{Expr, parse, source_lists};
use crate::board::kept::{Kept, KeptDrawing};
use serde_json::Value;
use std::collections::BTreeSet;

/// What the import leaves out because it hangs on items an export writes anew.
#[derive(Default)]
pub(super) struct Left {
    groups: usize,
    tuned: usize,
    locked: usize,
    free: usize,
}

/// Whether KiCad's layer `name` is one for notes, which no film is made of.
/// `Margin` is not: KiCad measures the edge clearance from it.
fn user_layer(name: &str) -> bool {
    matches!(name, "Dwgs.User" | "Cmts.User" | "Eco1.User" | "Eco2.User")
        || (1..=45).any(|n| name.strip_prefix("User.") == Some(n.to_string().as_str()))
}

/// The user layer `item` is drawn on, for a kind of drawing that KiCad 9 and
/// 10 both read as the other saves it. A text box is not one.
fn drawn_on_user_layer(item: &Expr) -> Option<&str> {
    let kind = matches!(
        item.head(),
        "gr_line" | "gr_rect" | "gr_circle" | "gr_arc" | "gr_poly" | "gr_curve" | "gr_text" | "dimension"
    );
    let on = |item: &Expr| item.child("layer").is_some_and(|layer| user_layer(layer.arg(1)));
    let text = item.head() != "dimension" || item.child("gr_text").is_none_or(on);
    (kind && on(item) && text).then(|| item.child("layer").unwrap().arg(1))
}

/// Whether a footprint's dimension is on a user layer.
pub(super) fn on_user_layer(item: &Expr) -> bool {
    drawn_on_user_layer(item).is_some()
}

fn yes(item: &Expr, key: &str) -> bool {
    item.child(key).is_some_and(|flag| flag.arg(1) == "yes")
}

/// Whether `item` of a board needs no more than a place in [`Kept`] or
/// [`Left`]. `index` is its place among the lists of the file `text`, whose
/// items are found once, in `sources`.
pub(super) fn board_item<'a>(
    item: &Expr,
    index: usize,
    text: &'a str,
    sources: &mut Option<Vec<&'a str>>,
    kept: &mut Kept,
    left: &mut Left,
) -> bool {
    match item.head() {
        "group" => left.groups += 1,
        // The tracks of a tuned length are saved as tracks too.
        "generated" => left.tuned += 1,
        _ => {
            let Some(layer) = drawn_on_user_layer(item) else { return false };
            let Some(source) = sources.get_or_insert_with(|| source_lists(text)).get(index) else { return false };
            // Never keep another item's text: it goes into a KiCad file as it is.
            if !parse(source).is_ok_and(|read| read == *item) {
                return false;
            }
            kept.drawings.push(KeptDrawing { layer: layer.to_owned(), source: (*source).to_owned() });
        }
    }
    true
}

/// Count the settings of a track, via, zone or edge line that are left out.
pub(super) fn note_flags(item: &Expr, left: &mut Left) {
    left.locked += usize::from(yes(item, "locked"));
    left.free += usize::from(item.head() == "via" && yes(item, "free"));
}

/// Whether a rule area has KiCad place parts in it.
pub(super) fn places_parts(area: &Expr) -> bool {
    area.child("placement").is_some_and(|placement| yes(placement, "enabled"))
}

/// Keep the origin `item`, `aux_axis_origin` or `grid_origin`.
pub(super) fn origin(item: &Expr, kept: &mut Kept) -> Result<(), String> {
    item.number(1)?;
    item.number(2)?;
    kept.origins.insert(item.head().to_owned(), format!("{} {}", item.arg(1), item.arg(2)));
    Ok(())
}

/// A board rule no film, fill or check here follows: what a router may offer,
/// limits of microvias, which are refused by name, and how finely curves are cut.
pub(super) fn board_rule(key: &str, value: &Value) -> bool {
    match key {
        "allow_microvias" | "allow_blind_buried_vias" => value.is_boolean(),
        "max_error" | "min_microvia_diameter" | "min_microvia_drill" => {
            value.as_f64().is_some_and(|v| (0. ..=1000.).contains(&v))
        }
        _ => false,
    }
}

/// A net class field that says only how the class is drawn or described, or
/// how large its microvias would be.
pub(in crate::kicad) fn class_field(key: &str, value: &Value) -> bool {
    match key {
        "bus_width" | "wire_width" | "microvia_diameter" | "microvia_drill" => {
            value.as_f64().is_some_and(|v| (0. ..=10_000.).contains(&v))
        }
        "line_style" => value.is_u64(),
        "pcb_color" | "schematic_color" => {
            value.as_str().is_some_and(|c| c.starts_with("rgb") && c != "rgba(0, 0, 0, 0.000)")
        }
        "description" => value.as_str().is_some_and(|text| !text.is_empty()),
        _ => false,
    }
}

/// Whether what a document keeps is what the import would have kept: it is
/// written into a KiCad file as it stands.
pub(crate) fn check(kept: &Kept) -> Result<(), String> {
    for (name, at) in &kept.origins {
        let numbers = at.split(' ').filter(|n| n.parse::<f64>().is_ok_and(f64::is_finite)).count();
        if !matches!(name.as_str(), "aux_axis_origin" | "grid_origin") || numbers != 2 || at.split(' ').count() != 2 {
            return Err(format!("The kept KiCad origin '{name}' is not two numbers"));
        }
    }
    for drawing in &kept.drawings {
        if drawn_on_user_layer(&parse(&drawing.source)?) != Some(drawing.layer.as_str()) {
            return Err(format!("A kept KiCad drawing is not one on {}", drawing.layer));
        }
    }
    if let Some((key, _)) = kept.rules.iter().find(|(key, value)| !board_rule(key, value)) {
        return Err(format!("The kept KiCad board rule '{key}' is not one that can be kept"));
    }
    if let Some((key, _)) = kept.classes.values().flatten().find(|(key, value)| !class_field(key, value)) {
        return Err(format!("The kept KiCad net class field '{key}' is not one that can be kept"));
    }
    Ok(())
}

/// What is kept and what is left out, one line for each kind.
pub(super) fn warnings(kept: &Kept, left: &Left) -> Vec<String> {
    let mut out = vec![];
    if !kept.origins.is_empty() {
        let named = |key, name| kept.origins.contains_key(key).then_some(name);
        let names: Vec<&str> = named("aux_axis_origin", "drill and placement origin").into_iter().chain(named("grid_origin", "grid origin")).collect();
        out.push(format!(
            "KiCad's {} {} kept for a KiCad export and not used: films, drills and the placement file are measured from the lower left corner of the board's outline",
            names.join(" and "),
            if names.len() > 1 { "are" } else { "is" }
        ));
    }
    if !kept.drawings.is_empty() {
        let layers: BTreeSet<&str> = kept.drawings.iter().map(|d| d.layer.as_str()).collect();
        out.push(format!(
            "{} KiCad drawings, texts or dimensions on user layers are kept for a KiCad export and not shown; no film is made of these layers: {}",
            kept.drawings.len(),
            layers.into_iter().collect::<Vec<_>>().join(", ")
        ));
    }
    if !kept.rules.is_empty() {
        let rules: Vec<String> = kept.rules.iter().map(|(key, value)| format!("{key} {value}")).collect();
        let curves = if kept.rules.contains_key("max_error") { "; curves in copper zones keep BREP's own accuracy, so KiCad may fill them in coarser steps" } else { "" };
        out.push(format!(
            "KiCad board settings are kept for a KiCad export and not used by the rule check: {}{curves}",
            rules.join(", ")
        ));
    }
    if !kept.classes.is_empty() {
        let classes: Vec<String> = (kept.classes.iter())
            .map(|(name, fields)| format!("{name} ({})", fields.keys().map(String::as_str).collect::<Vec<_>>().join(", ")))
            .collect();
        out.push(format!("KiCad net class settings that only draw, describe or size microvias are kept for a KiCad export and not used: {}", classes.join(", ")));
    }
    if !kept.colours.is_empty() {
        let colours: Vec<String> = kept.colours.iter().map(|(layer, colour)| format!("{layer} {colour}")).collect();
        out.push(format!("KiCad stackup colours are kept for a KiCad export and not shown; tell the manufacturer yourself: {}", colours.join(", ")));
    }
    if !kept.placement_areas.is_empty() {
        out.push(format!(
            "KiCad's automatic placement in {} rule area(s) is kept for a KiCad export; no part is moved by it here",
            kept.placement_areas.len()
        ));
    }
    for (count, what) in [
        (left.groups, "KiCad group(s) are left out, their items kept"),
        (left.tuned, "KiCad length-tuning pattern(s) are left out, their tracks kept as plain tracks"),
        (left.locked, "KiCad lock(s) on tracks, vias, zones, rule areas or board edges are left out, the items kept"),
        (left.free, "KiCad via(s) set not to follow the net they touch are kept with the net they have"),
    ] {
        if count > 0 {
            out.push(format!("{count} {what}; an exported project is without this"));
        }
    }
    out
}

