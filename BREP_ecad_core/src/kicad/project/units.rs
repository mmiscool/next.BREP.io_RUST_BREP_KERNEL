//! KiCad's placed units are the separately drawn gates of one physical part.
use super::{
    Expr, Symbol, field, fitting, hierarchy_source, mirror_pose, property, rotation, xy,
};
use crate::{GatePlacement, Point};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy)]
pub(super) struct Placed<'a> {
    pub item: &'a Expr,
    pub reference: &'a str,
    pub number: u32,
}

pub(super) fn placed<'a>(
    item: &'a Expr,
    instance: Option<(&str, &str)>,
) -> Result<Placed<'a>, String> {
    let template = property(item, "Reference")?;
    let annotation = instance
        .map(|(title, path)| {
            hierarchy_source::instance_record(item, title, path, template)
                .map(|record| (path, record))
        })
        .transpose()?;
    let reference = annotation.map_or(Ok(template), |(_, record)| field(record, "reference"))?;
    let number = |value: &str| {
        value
            .parse::<u32>()
            .ok()
            .filter(|unit| *unit > 0)
            .ok_or_else(|| format!("{reference}: invalid KiCad unit '{value}'"))
    };
    let local = item
        .child("unit")
        .map_or(Ok(1), |unit| number(unit.arg(1)))?;
    let unit = if let Some((path, record)) = annotation {
        let unit = number(field(record, "unit")?)?;
        // A shared drawing has one pose for each gate. KiCad can annotate
        // different unit assignments in its instances, which would change it.
        if unit != local {
            return Err(format!(
                "{reference}: KiCad instance '{path}' places unit {unit} but the shared drawing places unit {local}"
            ));
        }
        unit
    } else {
        local
    };
    Ok(Placed {
        item,
        reference,
        number: unit,
    })
}

/// The drawing's own definition of a placed symbol. KiCad names it `lib_name`
/// where the drawing holds a copy that differs from the library's `lib_id`.
pub(super) fn definition(item: &Expr) -> Result<&str, String> {
    field(item, if item.child("lib_name").is_some() { "lib_name" } else { "lib_id" })
}

/// The symbol's library id. The drawing's own copy goes by its own name there,
/// so two copies of one library symbol are never taken for the same symbol.
pub(super) fn library_id(item: &Expr) -> Result<String, String> {
    let id = field(item, "lib_id")?;
    if item.child("lib_name").is_none() {
        return Ok(id.to_owned());
    }
    let copy = definition(item)?;
    Ok(id.split_once(':').map_or_else(|| copy.to_owned(), |(library, _)| format!("{library}:{copy}")))
}

pub(super) struct Group<'a> {
    pub primary: &'a Expr,
    pub ids: Vec<&'a str>,
    pub gates: Vec<GatePlacement>,
}

pub(super) fn group<'a>(
    reference: &str,
    symbol: &Symbol,
    placed_units: &[Placed<'a>],
) -> Result<Group<'a>, String> {
    let count = symbol.gate_count();
    let mut by_unit = BTreeMap::new();
    for unit in placed_units {
        if unit.number > count || !symbol.pins.iter().any(|pin| pin.gate == unit.number) {
            return Err(format!(
                "{reference}: unit {} has no supported symbol definition",
                unit.number
            ));
        }
        if by_unit.insert(unit.number, unit.item).is_some() {
            return Err(format!(
                "{reference}: unit {} is placed more than once",
                unit.number
            ));
        }
    }
    for unit in 1..=count {
        if !by_unit.contains_key(&unit) {
            return Err(format!(
                "{reference}: unit {unit} is missing from this page; units on different pages are unsupported"
            ));
        }
    }
    let primary = by_unit[&1];
    let part_value = property(primary, "Value")?;
    let part_footprint = property(primary, "Footprint")?;
    let part_fitting = fitting::symbol(primary, reference)?;
    let (part_mirror, _) = mirror_pose(primary, rotation(primary.required("at")?)?)?;
    let mut ids = Vec::with_capacity(by_unit.len());
    let mut gates = Vec::with_capacity(by_unit.len());
    for (number, item) in by_unit {
        if library_id(item)? != symbol.library_id
            || property(item, "Value")? != part_value
            || property(item, "Footprint")? != part_footprint
            || fitting::symbol(item, reference)? != part_fitting
            || item
                .child("on_board")
                .is_some_and(|flag| flag.arg(1) != "yes")
        {
            return Err(format!(
                "{reference}: unit {number} disagrees with unit 1 on the symbol, footprint, value or fitting"
            ));
        }
        if item
            .child("convert")
            .is_some_and(|style| style.arg(1) != "1")
        {
            return Err(format!(
                "{reference}: unsupported body style on unit {number}"
            ));
        }
        let at = item.required("at")?;
        let (mirrored, rotation) = mirror_pose(item, rotation(at)?)?;
        ids.push(field(item, "uuid")?);
        gates.push(GatePlacement {
            gate: number,
            pivot: Point::default(),
            at: xy(at)?,
            rotation,
            reverse_mirror: mirrored != part_mirror,
        });
    }
    Ok(Group {
        primary,
        ids,
        gates,
    })
}

pub(super) fn placed_pins(
    symbol: &Symbol,
    unit: u32,
    at: Point,
    rotation: u8,
    mirror: bool,
) -> impl Iterator<Item = Point> + '_ {
    let gate = if symbol.gate_count() == 0 { 0 } else { unit };
    symbol
        .pins
        .iter()
        .filter(move |pin| pin.gate == gate)
        .map(move |pin| super::placed_pin(pin.at, at, rotation, mirror))
}

/// The board's optional unit names are labels. Its electrical information is
/// the partition of the physical pin numbers among the units.
pub(super) fn footprint_metadata(node: &Expr, symbol: &Symbol) -> bool {
    let mut actual = BTreeSet::new();
    let mut names = BTreeSet::new();
    for unit in node.list().iter().skip(1) {
        if unit.head() != "unit" || unit.list().len() != 3 {
            return false;
        }
        let (Some(name), Some(pins)) = (unit.child("name"), unit.child("pins")) else {
            return false;
        };
        if name.list().len() != 2 || name.arg(1).is_empty() || !names.insert(name.arg(1)) {
            return false;
        }
        let pins = &pins.list()[1..];
        let numbers: BTreeSet<_> = pins.iter().map(Expr::atom).collect();
        if numbers.len() != pins.len() || !actual.insert(numbers) {
            return false;
        }
    }
    let mut expected: BTreeMap<_, BTreeSet<_>> = BTreeMap::new();
    for pin in &symbol.pins {
        expected
            .entry(pin.gate)
            .or_default()
            .insert(pin.number.as_str());
    }
    actual == expected.into_values().collect()
}
