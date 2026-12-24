//! A KiCad board opened without its schematic ([`super::read_board_only`]).
//! BREP's nets are drawn on a sheet, so each footprint becomes a part with a
//! box symbol drawn here, one pin per numbered pad, set out on a grid.

use super::{Expr, Part, PadWarnings, models, property, read_part};
use crate::{Graphic, Pin, Point, Symbol};
use std::collections::{BTreeMap, BTreeSet};

pub(super) const WARNING: &str = "No KiCad schematic: the board opens with a sheet BREP drew from its footprints (a box \
symbol per part, one pin per numbered pad, the board's net named on every connected pin); the schematic and the board \
are not compared, and a KiCad export writes the board and project only";

pub(super) const NO_SETTINGS: &str =
    "No KiCad project file (.kicad_pro) beside the board: KiCad's own defaults apply to its net classes and design rules";

/// The settings of a project file KiCad has not yet written to.
pub(super) const DEFAULT_SETTINGS: &str = r#"{"meta":{"version":1}}"#;

/// Pin pitch and length, and the box's half width, in micrometres.
const PITCH: i32 = 2540;
const LENGTH: i32 = 2540;
const HALF_WIDTH: i32 = 5080;
/// Parts per row of the sheet's grid, and the grid's spacing.
const PER_ROW: usize = 8;
const COLUMN: i32 = 30_480;
const ROW_GAP: i32 = 10_160;

/// The pad numbers a footprint gives pins: each numbered copper pad's number
/// once, in natural order.
fn numbers(footprint: &Expr) -> Vec<String> {
    let mut numbers: Vec<String> = footprint
        .list()
        .iter()
        .filter(|item| item.head() == "pad" && !item.arg(1).is_empty() && !crate::kicad::paste_only(item))
        .map(|pad| pad.arg(1).to_owned())
        .collect::<BTreeSet<_>>()
        .into_iter()
        .collect();
    numbers.sort_by(|a, b| crate::footprint::natural_cmp(a, b));
    numbers
}

/// The rows a box of `pins` pins takes: the left side holds the first half.
fn rows(pins: usize) -> i32 {
    pins.div_ceil(2).max(1) as i32
}

/// A box with the footprint's numbered pads as pins, half down each side.
fn symbol(footprint: &Expr, reference: &str, numbers: &[String]) -> Symbol {
    let rows = rows(numbers.len());
    let pins = numbers
        .iter()
        .enumerate()
        .map(|(index, number)| {
            let left = (index as i32) < rows;
            let (side, row) = if left { (-1, index as i32) } else { (1, index as i32 - rows) };
            let y = row * PITCH;
            Pin {
                hidden: false,
                unit: 0,
                gate: 0,
                number: number.clone(),
                name: number.clone(),
                alternates: vec![],
                electrical_type: "passive".into(),
                at: Point::new(side * (HALF_WIDTH + LENGTH), y),
                end: Point::new(side * HALF_WIDTH, y),
            }
        })
        .collect();
    let (top, bottom) = (-PITCH, rows * PITCH);
    let corners = [(-HALF_WIDTH, top), (HALF_WIDTH, top), (HALF_WIDTH, bottom), (-HALF_WIDTH, bottom), (-HALF_WIDTH, top)];
    let prefix: String = reference.chars().take_while(|c| c.is_ascii_alphabetic()).collect();
    let footprint_id = footprint.arg(1);
    Symbol {
        unit_count: 1,
        properties: BTreeMap::from([("Footprint".to_owned(), footprint_id.to_owned())]),
        power_net: None,
        library_id: format!("Board:{footprint_id}"),
        reference_prefix: if prefix.is_empty() { "U".into() } else { prefix },
        description: "Drawn from the board's footprint".into(),
        graphics: vec![Graphic::Path(corners.iter().map(|&(x, y)| Point::new(x, y)).collect())],
        pins,
        graphic_gates: vec![],
        hide_pin_names: true,
        hide_pin_numbers: false,
    }
}

/// Where the `index`th part sits on the sheet: rows of [`PER_ROW`], each row
/// as tall as its tallest box.
fn sheet_at(index: usize, heights: &[i32]) -> Point {
    let row = index / PER_ROW;
    let y: i32 = heights.chunks(PER_ROW).take(row).map(|chunk| chunk.iter().max().unwrap() + ROW_GAP).sum();
    Point::new((index % PER_ROW) as i32 * COLUMN, y)
}

/// The `index`th footprint (by natural reference order) as a part, with the
/// pins its numbered pads give it and the place on the sheet its index gives.
pub(super) fn part(
    index: usize,
    heights: &[i32],
    reference: &str,
    footprint: &Expr,
    nets: &BTreeMap<String, String>,
    layer_count: u8,
    model_warnings: &mut models::ModelWarnings,
    pad_warnings: &mut PadWarnings,
) -> Result<Part, String> {
    let numbers = numbers(footprint);
    let value = property(footprint, "Value").unwrap_or("");
    let symbol = symbol(footprint, reference, &numbers);
    read_part(value, (sheet_at(index, heights), 0), footprint, reference, symbol, nets, layer_count, model_warnings, pad_warnings)
}

/// Each footprint's box height on the sheet, in order.
pub(super) fn heights<'a>(footprints: impl IntoIterator<Item = &'a Expr>) -> Vec<i32> {
    footprints.into_iter().map(|footprint| (rows(numbers(footprint).len()) + 1) * PITCH).collect()
}
