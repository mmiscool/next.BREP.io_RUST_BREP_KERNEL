//! KiCad's bill-of-materials, fitting and position-file settings read as a
//! part's [`crate::Fitting`]. The symbol says whether a part is in the bill of
//! materials and fitted, as KiCad's own bill of materials reads it; the
//! footprint says whether it is in the position file. A footprint that
//! disagrees with its symbol is named in one counted warning, never refused:
//! KiCad loads such a board and only its schematic parity check reports it.
//! On a board opened without its schematic the footprint's word is all there
//! is, and KiCad 9 and 10 go by it.

use super::super::Expr;
use std::collections::BTreeSet;

/// The settings of a footprint's `(attr ...)` list.
#[derive(Default)]
pub(super) struct FootprintAttributes {
    exclude_from_bom: bool,
    dnp: bool,
    exclude_from_pos_files: bool,
    /// The design rule exceptions it asks for, by KiCad's name.
    exceptions: Vec<&'static str>,
}

/// What the fitting settings of an import leave behind, named once each.
#[derive(Default)]
pub(super) struct FittingWarnings {
    /// Parts whose footprint does not say what its symbol says about the bill
    /// of materials.
    bom: BTreeSet<String>,
    /// Parts whose footprint does not say what its symbol says about fitting.
    dnp: BTreeSet<String>,
    /// Parts whose footprint asks for a design rule exception, by exception.
    exceptions: [BTreeSet<String>; 2],
}

const EXCEPTIONS: [&str; 2] = ["allow_missing_courtyard", "allow_soldermask_bridges"];

fn yes_no(item: &Expr, key: &str, name: &str) -> Result<Option<bool>, String> {
    let Some(flag) = item.child(key) else {
        return Ok(None);
    };
    match flag.arg(1) {
        "yes" => Ok(Some(true)),
        "no" => Ok(Some(false)),
        other => Err(format!("{name}: KiCad symbol setting ({key} {other}) is neither yes nor no")),
    }
}

/// The bill of materials and fitting a placed symbol asks for. A design
/// variant, which would give one placement other settings, is refused by name.
pub(super) fn symbol(item: &Expr, name: &str) -> Result<crate::Fitting, String> {
    let variant = item.child("variant").is_some()
        || item
            .child("instances")
            .into_iter()
            .flat_map(|instances| instances.list())
            .filter(|record| record.head() == "project")
            .flat_map(|record| record.list())
            .filter(|path| path.head() == "path")
            .any(|path| path.child("variant").is_some());
    if variant {
        return Err(format!(
            "{name}: KiCad design variants are not imported yet; this symbol has one"
        ));
    }
    Ok(crate::Fitting {
        exclude_from_bom: yes_no(item, "in_bom", name)? == Some(false),
        do_not_populate: yes_no(item, "dnp", name)? == Some(true),
        exclude_from_position_files: false,
    })
}

/// The settings of a footprint's `(attr ...)` list. A footprint with none is
/// KiCad's unspecified type, with nothing left out.
pub(super) fn footprint(node: &Expr, reference: &str) -> Result<FootprintAttributes, String> {
    let mut attributes = FootprintAttributes::default();
    for list in node.list().iter().filter(|field| field.head() == "attr") {
        for token in list.list().iter().skip(1) {
            match token.atom() {
                "smd" | "through_hole" => {}
                "exclude_from_bom" => attributes.exclude_from_bom = true,
                "dnp" => attributes.dnp = true,
                "exclude_from_pos_files" => attributes.exclude_from_pos_files = true,
                "board_only" => {
                    return Err(format!(
                        "{reference}: KiCad footprint is marked as not in the schematic (board_only), yet a schematic symbol places it"
                    ));
                }
                atom => match EXCEPTIONS.iter().find(|exception| **exception == atom) {
                    Some(exception) => attributes.exceptions.push(exception),
                    None => {
                        return Err(format!(
                            "{reference}: unsupported KiCad footprint attribute '{}'",
                            if atom.is_empty() { token.head() } else { atom }
                        ));
                    }
                },
            }
        }
    }
    Ok(attributes)
}

impl FittingWarnings {
    /// The part's fitting: the symbol's word for the bill of materials and
    /// fitting and the footprint's for the position file, noting where the
    /// footprint says otherwise. With no `symbol`, the footprint's for all three.
    pub(super) fn settle(
        &mut self,
        name: &str,
        symbol: Option<crate::Fitting>,
        footprint: &FootprintAttributes,
    ) -> crate::Fitting {
        let symbol = symbol.unwrap_or(crate::Fitting {
            exclude_from_bom: footprint.exclude_from_bom,
            do_not_populate: footprint.dnp,
            exclude_from_position_files: false,
        });
        if footprint.exclude_from_bom != symbol.exclude_from_bom {
            self.bom.insert(name.to_owned());
        }
        if footprint.dnp != symbol.do_not_populate {
            self.dnp.insert(name.to_owned());
        }
        for exception in &footprint.exceptions {
            let index = EXCEPTIONS.iter().position(|e| e == exception).expect("a known exception");
            self.exceptions[index].insert(name.to_owned());
        }
        crate::Fitting {
            exclude_from_position_files: footprint.exclude_from_pos_files,
            ..symbol
        }
    }

    pub(super) fn into_warnings(self) -> Vec<String> {
        let list = |set: &BTreeSet<String>| {
            let mut names: Vec<_> = set.iter().map(String::as_str).collect();
            names.sort_by(|a, b| crate::footprint::natural_cmp(a, b));
            names.join(", ")
        };
        let mut warnings = Vec::new();
        let disagree: BTreeSet<String> = self.bom.union(&self.dnp).cloned().collect();
        if !disagree.is_empty() {
            let mut kinds = Vec::new();
            if !self.bom.is_empty() {
                kinds.push(format!("{} on the bill of materials", self.bom.len()));
            }
            if !self.dnp.is_empty() {
                kinds.push(format!("{} on do-not-populate", self.dnp.len()));
            }
            warnings.push(format!(
                "{} KiCad footprints do not match their symbol's bill-of-materials or do-not-populate setting ({}); the symbol's setting was taken, as KiCad's bill of materials takes it, and the placement file marks parts not fitted by it too, where KiCad's position export goes by the footprint: {}",
                disagree.len(),
                kinds.join(", "),
                list(&disagree)
            ));
        }
        for (exception, names) in EXCEPTIONS.iter().zip(&self.exceptions) {
            if !names.is_empty() {
                warnings.push(format!(
                    "{} KiCad footprints ask for the design rule exception '{exception}', which is not kept; BREP's design rule check treats them as any other part: {}",
                    names.len(),
                    list(names)
                ));
            }
        }
        warnings
    }
}
