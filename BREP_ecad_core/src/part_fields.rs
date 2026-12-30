//! What a part's own fields say (its manufacturer, its part numbers, a rating):
//! where they are kept, which one counts, and the bill-of-materials column each
//! belongs in.
//!
//! A field may stand on the part itself ([`crate::Component::fields`], as its
//! schematic symbol holds it), on its symbol's library definition, and on its
//! footprint on the board ([`crate::board::Placement::fields`]).

use crate::board::field_text::FieldText;
use crate::board::footprint_texts::PlacedField;
use crate::fabrication::{Unfitted, natural};
use crate::{Component, Document};
use std::collections::{BTreeMap, BTreeSet};
use uuid::Uuid;

/// Format version of any document holding a part with fields of its own
/// ([`Component::fields`]): newer than every other, so an earlier build
/// refuses it instead of ordering parts without their numbers.
pub const PART_FIELDS_DOCUMENT_VERSION: u32 = 35;

/// The columns the bill of materials knows by many names, in their order, each
/// with the field names read as it. A name is compared by its letters and
/// digits alone, in any case, with `#` read as "number".
const COLUMNS: [(&str, &[&str]); 5] = [
    (
        "Manufacturer",
        &["manufacturer", "manufacturername", "mfr", "mfrname", "mfg", "mfgname", "manf"],
    ),
    (
        MANUFACTURER_PART_NUMBER,
        &[
            "mpn", "manufacturerpartnumber", "manufacturerpartno", "manufacturerpart", "manufacturerpn",
            "mfrpartnumber", "mfrpartno", "mfrpart", "mfrpn", "mfgpartnumber", "mfgpartno", "mfgpart", "mfgpn",
            "manfnumber", "manfpartnumber",
        ],
    ),
    (
        "Supplier",
        &["supplier", "supplier1", "suppliername", "suppliername1", "distributor", "distributor1", "vendor", "vendor1"],
    ),
    (
        SUPPLIER_PART_NUMBER,
        &[
            "supplierpartnumber", "supplierpartnumber1", "supplier1partnumber", "supplierpartno", "supplierpart",
            "supplierpn", "spn", "distributorpartnumber", "distributorpartnumber1", "distributor1partnumber",
            "vendorpartnumber", "vendorpartnumber1", "vendor1partnumber",
        ],
    ),
    (
        LCSC_PART_NUMBER,
        &["lcscpartnumber", "lcscpart", "lcscpartno", "lcscpn", "lcscnumber", "lcsc", "jlcpcbpartnumber", "jlcpcbpart", "jlcpartnumber", "jlcpart"],
    ),
];
/// The header of the manufacturer's part number.
pub const MANUFACTURER_PART_NUMBER: &str = "Manufacturer Part Number";
/// The headers whose value an order is placed by.
const NUMBERS: [&str; 3] = [MANUFACTURER_PART_NUMBER, SUPPLIER_PART_NUMBER, LCSC_PART_NUMBER];
const SUPPLIER_PART_NUMBER: &str = "Supplier Part Number";
const LCSC_PART_NUMBER: &str = "LCSC Part #";
/// Headers the file has whatever the fields are.
const FIXED: [&str; 5] = ["Comment", "Designator", "Footprint", "Quantity", "DNP"];

/// Whether a field is the user's: not one KiCad gives every part and uses
/// itself, which no bill of materials here has carried.
pub fn is_user_field(name: &str) -> bool {
    !name.trim().is_empty()
        && !matches!(
            name,
            "Reference" | "Value" | "Footprint" | "Datasheet" | "Description" | "Sheetname" | "Sheetfile" | "Intersheetrefs"
        )
        && !name.starts_with("ki_")
        && !name.starts_with("Sim.")
}

/// What a field says, or nothing: blank, or KiCad's older `~` for blank.
pub(crate) fn said(value: &str) -> Option<&str> {
    Some(value.trim()).filter(|v| !v.is_empty() && *v != "~")
}

/// Whether what stands in a part number field cannot be a number to order by:
/// several words, or no digit at all (`TBD`, `any`, `generic`); for LCSC's,
/// anything but a C and digits. It names a few real numbers too, which costs a
/// look; one it missed would cost an order.
fn unsettled(header: &str, value: &str) -> bool {
    if header == LCSC_PART_NUMBER {
        let digits = value.strip_prefix(['C', 'c']).unwrap_or("");
        return digits.is_empty() || !digits.chars().all(|c| c.is_ascii_digit());
    }
    value.split_whitespace().nth(1).is_some() || !value.chars().any(|c| c.is_ascii_digit())
}

/// The column of [`COLUMNS`] a field is read as, and its rank among the names
/// read so.
fn known(name: &str) -> Option<(usize, usize)> {
    let plain: String = name
        .replace('#', "number")
        .chars()
        .filter(|c| c.is_alphanumeric())
        .flat_map(char::to_lowercase)
        .collect();
    COLUMNS
        .iter()
        .enumerate()
        .find_map(|(column, (_, names))| names.iter().position(|n| *n == plain).map(|rank| (column, rank)))
}

/// A part's fields by bill-of-materials column. Where two of its fields are
/// read as one column and differ, the better known name has it and the other
/// keeps a column under its own name.
pub(crate) fn columns(fields: &BTreeMap<String, String>) -> BTreeMap<String, String> {
    let mut known_first: Vec<_> = fields.iter().map(|(name, value)| (known(name), name, value)).collect();
    known_first.sort_by_key(|(known, name, _)| (known.unwrap_or((usize::MAX, 0)), *name));
    let mut out: BTreeMap<String, String> = BTreeMap::new();
    for (known, name, value) in known_first {
        let own = || {
            let taken = FIXED.contains(&name.as_str()) || COLUMNS.iter().any(|(header, _)| header == name);
            if taken { format!("{name} (field)") } else { name.clone() }
        };
        let header = match known {
            Some((column, _)) => match out.get(COLUMNS[column].0) {
                None => COLUMNS[column].0.to_owned(),
                Some(same) if same == value => continue,
                Some(_) => own(),
            },
            None => own(),
        };
        out.insert(header, value.clone());
    }
    out
}

/// The headers in use, the known columns first in their order, then the rest
/// by name.
pub(crate) fn headers<'a>(parts: impl Iterator<Item = &'a BTreeMap<String, String>>) -> Vec<String> {
    let used: BTreeSet<&String> = parts.flat_map(BTreeMap::keys).collect();
    let rank = |name: &str| COLUMNS.iter().position(|(header, _)| *header == name).unwrap_or(COLUMNS.len());
    let mut used: Vec<String> = used.into_iter().cloned().collect();
    used.sort_by(|a, b| (rank(a), a).cmp(&(rank(b), b)));
    used
}

impl Component {
    /// What the part's symbol says for each user field: the part's own, else
    /// its library definition's. A field the part leaves blank is blank,
    /// whatever the library says, as KiCad has it.
    pub fn symbol_fields(&self) -> BTreeMap<String, String> {
        self.symbol
            .properties
            .iter()
            .chain(&self.fields)
            .filter(|(name, _)| is_user_field(name))
            .map(|(name, value)| (name.clone(), value.clone()))
            .collect()
    }
}

impl Document {
    /// What is to be settled before the parts are ordered, naming each part:
    /// a part number field that holds no number, a fitted part with no number
    /// at all, and a supplier's number that stands beside two different
    /// manufacturer's numbers. The files are written the same either way.
    pub fn unsettled_notes(&self, unfitted: Unfitted) -> Vec<String> {
        let mut parts: Vec<_> = self.bom_parts(unfitted).map(|c| (c, self.bom_fields(c))).collect();
        parts.sort_by_key(|(c, _)| natural(&c.reference));
        let number = |fields: &BTreeMap<String, String>, header: &str| fields.get(header).cloned();
        let mut worded = vec![];
        let mut without = vec![];
        // By supplier's number in any case: as first written, the manufacturer's numbers beside it, and the parts.
        let mut supplied: BTreeMap<(&str, String), (String, BTreeSet<String>, Vec<&str>)> = BTreeMap::new();
        for (part, fields) in &parts {
            let mut words: Vec<String> =
                NUMBERS.iter().filter_map(|h| number(fields, h).filter(|v| unsettled(h, v))).collect();
            words.dedup();
            if !words.is_empty() {
                worded.push(format!("{} ({})", part.reference, words.join("; ")));
            }
            if !part.fitting.do_not_populate && NUMBERS.iter().all(|h| !fields.contains_key(*h)) {
                without.push(part.reference.as_str());
            }
            // Words, or a number with a note behind it, are named above and are
            // no second number: they put no right part in doubt.
            let maker = number(fields, MANUFACTURER_PART_NUMBER).filter(|v| !unsettled(MANUFACTURER_PART_NUMBER, v));
            let Some(maker) = maker else { continue };
            for header in [SUPPLIER_PART_NUMBER, LCSC_PART_NUMBER] {
                if let Some(value) = number(fields, header).filter(|v| !unsettled(header, v)) {
                    let (_, makers, references) =
                        supplied.entry((header, value.to_lowercase())).or_insert_with(|| (value, BTreeSet::new(), vec![]));
                    makers.insert(maker.to_lowercase());
                    references.push(&part.reference);
                }
            }
        }
        let mut out = vec![];
        if !worded.is_empty() {
            out.push(format!("To be settled before ordering: a part number field holds no number on {}.", worded.join(", ")));
        }
        if !without.is_empty() {
            let all = without.len() == parts.iter().filter(|(c, _)| !c.fitting.do_not_populate).count();
            let which = if all { "no part has a part number".into() } else { format!("these fitted parts have no part number: {}", without.join(", ")) };
            out.push(format!("To be settled before ordering: {which}."));
        }
        for ((header, _), (value, makers, references)) in supplied.into_iter().filter(|(_, (_, makers, _))| makers.len() > 1) {
            out.push(format!(
                "To be settled before ordering: {header} {value} stands beside {} different manufacturer part numbers, on {}.",
                makers.len(),
                references.join(", ")
            ));
        }
        out
    }

    /// Every user field of part `id`, blank ones too: what the part's own
    /// symbol says, else what its footprint on the board does, else its
    /// library definition's. The footprint is this very part's and the
    /// definition is not: a document an earlier build imported kept a number
    /// of the part on its footprint alone.
    pub fn part_fields(&self, id: Uuid) -> BTreeMap<String, String> {
        let part = self.components.iter().find(|c| c.id == id);
        let mut out: BTreeMap<String, String> =
            part.into_iter().flat_map(|c| c.fields.clone()).filter(|(name, _)| is_user_field(name)).collect();
        for field in self.board.placement(id).into_iter().flat_map(|p| &p.fields).filter(|f| is_user_field(&f.name)) {
            let value = out.entry(field.name.clone()).or_default();
            if said(value).is_none() {
                value.clone_from(&field.value);
            }
        }
        for (name, value) in part.into_iter().flat_map(|c| &c.symbol.properties).filter(|(name, _)| is_user_field(name)) {
            out.entry(name.clone()).or_insert_with(|| value.clone());
        }
        out
    }

    /// Set user field `name` of part `id` wherever the part keeps it, so its
    /// symbol, its footprint and a printed text that stands for the field say
    /// the same. A field it has nowhere goes on the part, or on the footprint
    /// of a board opened without its schematic, which is what a KiCad export
    /// of that board writes. Every placement of a symbol on a shared sheet
    /// follows. Returns whether anything changed.
    pub fn set_part_field(&mut self, id: Uuid, name: &str, value: &str) -> bool {
        let name = name.trim();
        if !is_user_field(name) || name.chars().chain(value.chars()).any(char::is_control) {
            return false;
        }
        let ids = self.shared_placements(id);
        let before = (self.components.clone(), self.board.placements.clone());
        let on_footprint = |d: &Self, id| d.board.placement(id).is_some_and(|p| p.fields.iter().any(|f| f.name == name));
        let new_on_board = self.generated_sheet && self.board.placement(id).is_some();
        for &id in &ids {
            let placed = on_footprint(self, id);
            if let Some(field) =
                self.board.placements.iter_mut().filter(|p| p.component == id).flat_map(|p| &mut p.fields).find(|f| f.name == name)
            {
                field.value = value.to_owned();
            }
            let Some(c) = self.components.iter_mut().find(|c| c.id == id && c.symbol.power_net.is_none()) else { continue };
            let library = c.symbol.properties.contains_key(name);
            if value.is_empty() && !library {
                c.fields.remove(name);
            } else if library || c.fields.contains_key(name) || !(placed || new_on_board) {
                c.fields.insert(name.to_owned(), value.to_owned());
            } else if !placed && let Some(p) = self.board.placements.iter_mut().find(|p| p.component == id) {
                let look = FieldText { hidden: true, ..p.reference_text() };
                p.fields.push(PlacedField { name: name.to_owned(), value: value.to_owned(), look });
            }
        }
        // Parts that share a symbol hold the same fields, wherever one is placed.
        if let Some(fields) = self.components.iter().find(|c| c.id == id).map(|c| c.fields.clone()) {
            for c in self.components.iter_mut().filter(|c| ids.contains(&c.id)) {
                c.fields.clone_from(&fields);
            }
        }
        self.refresh_version();
        before != (self.components.clone(), self.board.placements.clone())
    }

    /// Part `id` and every other placement of its symbol on a shared sheet.
    fn shared_placements(&self, id: Uuid) -> Vec<Uuid> {
        for (_, instances) in self.repeated_hierarchy.iter().flat_map(|h| h.files()) {
            let slot = instances.iter().find_map(|i| i.components.iter().find(|(_, c)| **c == id).map(|(slot, _)| slot));
            if let Some(slot) = slot {
                return instances.iter().filter_map(|i| i.components.get(slot).copied()).collect();
            }
        }
        vec![id]
    }
}
