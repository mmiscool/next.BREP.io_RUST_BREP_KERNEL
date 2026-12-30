//! The user fields a KiCad project's symbols and footprints give each part.

use super::Expr;
use crate::Symbol;
use crate::board::footprint_texts::PlacedField;
use crate::part_fields::{is_user_field, said};
use std::collections::{BTreeMap, BTreeSet};

/// Where a part's fields do not agree, for the import's warnings: each entry
/// is `R1 (MPN)`.
#[derive(Default)]
pub(super) struct FieldWarnings {
    units: BTreeSet<String>,
    differ: BTreeSet<String>,
    footprint_only: BTreeSet<String>,
}

impl FieldWarnings {
    /// The fields of part `name`, placed as the symbols `units`. Units that
    /// differ are joined in the order of their texts, as KiCad's bill of
    /// materials joins them. A field only the library definition has is blank:
    /// KiCad reads the placed symbol alone.
    pub(super) fn read<'a>(
        &mut self,
        name: &str,
        units: impl Iterator<Item = &'a Expr>,
        symbol: &Symbol,
        footprint: &[PlacedField],
    ) -> BTreeMap<String, String> {
        let mut found: BTreeMap<String, BTreeSet<&str>> =
            symbol.properties.keys().filter(|n| is_user_field(n)).map(|n| (n.clone(), BTreeSet::new())).collect();
        for item in units.flat_map(|unit| unit.list()).filter(|e| e.head() == "property" && is_user_field(e.arg(1))) {
            let values = found.entry(item.arg(1).to_owned()).or_default();
            values.extend(Some(item.arg(2)).filter(|v| said(v).is_some()));
        }
        let mut out = BTreeMap::new();
        for (field, values) in found {
            if values.len() > 1 {
                self.units.insert(format!("{name} ({field})"));
            }
            out.insert(field, values.into_iter().collect::<Vec<_>>().join(","));
        }
        for field in footprint.iter().filter(|f| is_user_field(&f.name)) {
            let Some(board) = said(&field.value) else { continue };
            match out.get(&field.name).and_then(|v| said(v)) {
                None => self.footprint_only.insert(format!("{name} ({})", field.name)),
                Some(sheet) if sheet != board => self.differ.insert(format!("{name} ({})", field.name)),
                Some(_) => continue,
            };
        }
        out
    }

    pub(super) fn into_warnings(self) -> Vec<String> {
        let say = |found: BTreeSet<String>, what: &str| {
            let mut names: Vec<_> = found.into_iter().collect();
            names.sort_by(|a, b| crate::footprint::natural_cmp(a, b));
            (!names.is_empty()).then(|| format!("{} {what}: {}", names.len(), names.join(", ")))
        };
        [
            say(self.differ, "KiCad footprint fields do not match their symbol's; the parts BOM takes the symbol's, as KiCad's does"),
            say(self.footprint_only, "KiCad fields are filled in on the footprint only; the parts BOM takes them from there, where KiCad's leaves them out"),
            say(self.units, "KiCad fields differ between the units of one part; the parts BOM lists every value, as KiCad's does"),
        ]
        .into_iter()
        .flatten()
        .collect()
    }
}
