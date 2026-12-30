//! The checked, in-memory tree for an editable KiCad project.

use super::project_net_classes;
use crate::board::{
    CopperRef, CustomConstraint, DesignRules, Footprint, Placement, RuleCondition, RuleLayers, ViaKind, layer_name,
};
use crate::hierarchy::repeated::{ChildInstance, RepeatedHierarchy};
use crate::hierarchy::{ChildSheet, Hierarchy, SheetSymbol};
use crate::{Component, Document, DocumentKind, Point, Uuid};
use serde_json::json;
use std::collections::{BTreeMap, BTreeSet};

mod pcb;
mod images;
mod profile;
mod schematic;

const LIBRARY: &str = "BREP_Project";

/// The KiCad version that will open the project.
#[derive(Clone, Copy, Default, PartialEq, Eq)]
pub enum Edition {
    Nine,
    #[default]
    Ten,
}

impl Edition {
    fn pcb_revision(self) -> &'static str {
        match self {
            Self::Nine => "20241229",
            Self::Ten => "20260206",
        }
    }

    fn schematic_revision(self) -> &'static str {
        match self {
            Self::Nine => "20250114",
            Self::Ten => "20260306",
        }
    }
}

fn check_kicad9(document: &Document) -> Result<(), String> {
    let board = &document.board;
    if board.layer_count % 2 != 0 || board.layer_count < 2 {
        return Err(format!(
            "KiCad 9 export supports an even number of copper layers from 2 to {}, but this board has {}",
            crate::board::MAX_COPPER_LAYERS,
            board.layer_count
        ));
    }
    if board.layer_count > 2 {
        if board.stackup.is_none() {
            return Err(format!(
                "KiCad 9 export needs an explicit physical {}-layer stack",
                board.layer_count
            ));
        }
        if let Some(via) = board.vias.iter().find(|via| via.span.is_some()) {
            let kind = match via.kind(board.layer_count) {
                ViaKind::Blind => "blind via",
                ViaKind::Buried => "buried via",
                ViaKind::Through => "through via with an explicit span",
            };
            return Err(format!(
                "KiCad 9 export cannot preserve the {kind} at {} mm",
                xy(via.at)
            ));
        }
    }
    Ok(())
}

struct Part<'a> {
    component: &'a Component,
    placement: &'a Placement,
    definition: usize,
    nets: BTreeMap<&'a str, String>,
    child: Option<(Sheet<'a>, Uuid)>,
}

#[derive(Clone, Copy)]
struct Sheet<'a> {
    id: Uuid,
    name: &'a str,
    page_number: &'a str,
    symbol: &'a SheetSymbol,
}

impl<'a> From<&'a ChildSheet> for Sheet<'a> {
    fn from(child: &'a ChildSheet) -> Self {
        Self {
            id: child.id,
            name: &child.name,
            page_number: &child.page_number,
            symbol: &child.symbol,
        }
    }
}

impl<'a> From<&'a ChildInstance> for Sheet<'a> {
    fn from(child: &'a ChildInstance) -> Self {
        Self {
            id: child.id,
            name: &child.name,
            page_number: &child.page_number,
            symbol: &child.symbol,
        }
    }
}

struct Definition<'a> {
    component: &'a Component,
    footprint: &'a Footprint,
    /// The board's embedded file data, for the footprint's `embedded` files.
    embedded: &'a [crate::board::EmbeddedFile],
    for_bottom: bool,
    name: String,
}

impl Definition<'_> {
    fn library_id(&self) -> String {
        format!("{LIBRARY}:{}", self.name)
    }
}

struct Project<'a> {
    edition: Edition,
    stem: &'a str,
    document: &'a Document,
    hierarchy: Option<&'a Hierarchy>,
    repeated: Option<&'a RepeatedHierarchy>,
    class_labels: BTreeMap<Uuid, String>,
    definitions: Vec<Definition<'a>>,
    parts: Vec<Part<'a>>,
    track_nets: Vec<String>,
    via_nets: Vec<String>,
}

/// Validate the native PCB and produce all files in one KiCad 10 project tree.
/// Keys are relative file paths. The caller owns all filesystem operations.
pub fn write(stem: &str, document: &Document) -> Result<BTreeMap<String, String>, String> {
    write_edition(stem, document, Edition::Ten)
}

/// Produce a checked project tree for the selected KiCad version.
pub fn write_edition(
    stem: &str,
    document: &Document,
    edition: Edition,
) -> Result<BTreeMap<String, String>, String> {
    let repeated = document.repeated_hierarchy.as_ref();
    let project = Project::prepare(stem, document, repeated, edition)?;
    let mut ids = Ids::new(document);
    let root = document
        .schematic_hierarchy_root()
        .unwrap_or_else(|| ids.next());
    let root_schematic = schematic::write(&project, root, false, &mut ids);
    let child_schematic = (project.hierarchy.is_some() || repeated.is_some())
        .then(|| schematic::write(&project, root, true, &mut ids));
    let mut files = BTreeMap::from([
        (
            format!("{stem}.kicad_pro"),
            write_settings(stem, &document.board, edition),
        ),
        (format!("{stem}.kicad_sch"), root_schematic),
        (format!("{stem}.kicad_pcb"), pcb::write(&project, &mut ids)),
        (format!("{LIBRARY}.kicad_sym"), schematic::library(&project)),
        (
            "sym-lib-table".into(),
            library_table("sym", &format!("{LIBRARY}.kicad_sym")),
        ),
        (
            "fp-lib-table".into(),
            library_table("fp", &format!("{LIBRARY}.pretty")),
        ),
    ]);
    if let Some(child) = child_schematic {
        files.insert(project.child_file(), child);
    }
    // A sheet BREP drew from a board is not the user's schematic: written
    // beside their board, KiCad and they would take it for one, and it could
    // stand in for theirs. The board and project go back alone.
    if document.generated_sheet {
        files.remove(&format!("{stem}.kicad_sch"));
        files.remove(&format!("{LIBRARY}.kicad_sym"));
        files.remove("sym-lib-table");
    }
    if !document.board.rules.custom.is_empty() || !document.board.rules.unenforced.is_empty() {
        files.insert(format!("{stem}.kicad_dru"), write_custom_rules(document));
    }
    for definition in &project.definitions {
        files.insert(
            format!("{LIBRARY}.pretty/{}.kicad_mod", definition.name),
            pcb::library_footprint(definition, edition),
        );
    }
    if let Some((name, _)) = files.iter().find(|(_, text)| text.len() > 32 * 1024 * 1024) {
        return Err(format!(
            "KiCad file '{name}' exceeds the supported 32 MiB size"
        ));
    }
    Ok(files)
}

impl<'a> Project<'a> {
    fn child_file(&self) -> String {
        format!("{}-child.kicad_sch", self.stem)
    }

    fn sheets(&self) -> impl Iterator<Item = Sheet<'a>> + '_ {
        self.hierarchy
            .iter()
            .map(|hierarchy| Sheet::from(&hierarchy.child))
            .chain(
                self.repeated
                    .iter()
                    .flat_map(|repeated| repeated.instances.iter().map(Sheet::from)),
            )
    }

    fn prepare(
        stem: &'a str,
        document: &'a Document,
        repeated: Option<&'a RepeatedHierarchy>,
        edition: Edition,
    ) -> Result<Self, String> {
        if !portable_stem(stem) {
            return Err(format!("'{stem}' is not a portable KiCad project name"));
        }
        if document.kind != DocumentKind::Schematic || !document.zones.is_empty() {
            return Err("KiCad export needs the PCB schematic from a single assembly".into());
        }
        if !document.no_connects.is_empty() || !document.power_flags.is_empty() {
            return Err(
                "KiCad export of no-connect markers and power flags is outside this slice".into(),
            );
        }
        document.validate()?;
        if repeated.is_some_and(RepeatedHierarchy::is_multi_file) {
            return Err("KiCad export of child sheets drawn from more than one schematic file is not supported yet".into());
        }
        if edition == Edition::Nine {
            check_kicad9(document)?;
        }
        pcb::check_board(&document.board, edition)?;
        let hierarchy = document.hierarchy.as_ref();
        let imported_names = if let Some(hierarchy) = hierarchy {
            schematic::check_hierarchy(document, hierarchy)?;
            Some(&hierarchy.imported_net_names)
        } else if let Some(repeated) = repeated {
            schematic::check_repeated(document, repeated)?;
            Some(&repeated.imported_net_names)
        } else if document.generated_sheet {
            // No schematic is written: each label names the board's own net,
            // which the board file keeps as it was read.
            None
        } else {
            for label in &document.labels {
                let name = label.name.strip_prefix('/').unwrap_or(&label.name);
                if name.is_empty()
                    || name.contains('/')
                    || name.chars().any(char::is_whitespace)
                    || name.contains(['{', '}', '[', ']', '\\'])
                {
                    return Err(format!(
                        "KiCad export cannot preserve the net name '{}'",
                        label.name
                    ));
                }
            }
            None
        };
        let netlist = document.netlist();
        for net in &netlist.nets {
            if !net.pins.is_empty()
                && net.labels.is_empty()
                && imported_names.is_none_or(|names| {
                    net.name.starts_with("N$")
                        || names.iter().any(|binding| binding.name == net.name)
                })
            {
                let pin = &net.pins[0];
                let named_net = if imported_names.is_some() {
                    format!(" (net '{}')", net.name)
                } else {
                    String::new()
                };
                return Err(format!(
                    "{} pin {} needs a named net for this KiCad export slice{named_net}",
                    pin.reference, pin.number,
                ));
            }
            if net.labels.len() > 1 {
                return Err(format!(
                    "KiCad export cannot reproduce the aliases on net '{}'",
                    net.name
                ));
            }
        }
        let named_nets: BTreeSet<_> = netlist
            .nets
            .iter()
            .filter(|net| !net.pins.is_empty())
            .map(|net| net.name.as_str())
            .collect();
        let class_labels = project_net_classes::export_labels(document, &named_nets)?;
        if let Some(zone) = document
            .board
            .zones
            .iter()
            .find(|zone| !named_nets.contains(zone.net.as_str()))
        {
            return Err(format!(
                "PCB zone '{}' has no schematic terminals",
                zone.net
            ));
        }
        let pin_nets = crate::board::pin_nets(&netlist);
        let placements: BTreeMap<_, _> = document
            .board
            .placements
            .iter()
            .map(|placement| (placement.component, placement))
            .collect();
        let mut occurrences = BTreeSet::new();
        let mut checked_files = BTreeSet::new();
        let mut definitions: Vec<Definition<'_>> = Vec::new();
        let mut names = BTreeSet::new();
        let mut parts = Vec::new();
        let mut child_parts = BTreeMap::new();
        if let Some(hierarchy) = hierarchy {
            let sheet = Sheet::from(&hierarchy.child);
            child_parts.extend(
                hierarchy
                    .child
                    .components
                    .iter()
                    .map(|&id| (id, (sheet, id))),
            );
        }
        if let Some(repeated) = repeated {
            for instance in &repeated.instances {
                let sheet = Sheet::from(instance);
                child_parts.extend(
                    instance
                        .components
                        .iter()
                        .map(|(&slot, &id)| (id, (sheet, slot))),
                );
            }
        }
        let mut slot_definitions = BTreeMap::new();
        for component in &document.components {
            let occurrence = component
                .part
                .as_ref()
                .and_then(|part| part.instance.as_deref())
                .filter(|occurrence| !occurrence.is_empty())
                .ok_or_else(|| {
                    format!("{} needs a linked assembly occurrence", component.reference)
                })?;
            if !occurrences.insert(occurrence) {
                return Err(format!(
                    "{} shares an assembly occurrence with another part",
                    component.reference
                ));
            }
            let placement = placements
                .get(&component.id)
                .ok_or_else(|| format!("{} has no board placement", component.reference))?;
            schematic::check_part(component)?;
            pcb::check_part(component, placement)?;
            for file in &placement.footprint.embedded {
                let store = &document.board.embedded_files;
                let Ok(at) = store.binary_search_by(|d| d.checksum.cmp(&file.checksum)) else {
                    return Err(format!(
                        "{}: the embedded file '{}' has no data on this board",
                        component.reference, file.name
                    ));
                };
                if checked_files.insert(at) {
                    super::project::models::check_for_kicad(&store[at]).map_err(|error| {
                        format!("{}: the embedded file '{}' {error}", component.reference, file.name)
                    })?;
                }
            }
            let footprint = &placement.footprint;
            let definition = definitions
                .iter()
                .position(|d| {
                    d.component.symbol == component.symbol
                        && d.component.gates.iter().map(|gate| gate.pivot)
                            .eq(component.gates.iter().map(|gate| gate.pivot))
                        && d.footprint == footprint
                        && d.for_bottom == placement.bottom
                })
                .unwrap_or_else(|| {
                    let index = definitions.len();
                    definitions.push(Definition {
                        component,
                        footprint,
                        embedded: &document.board.embedded_files,
                        for_bottom: placement.bottom,
                        name: definition_name(component, &mut names),
                    });
                    index
                });
            let nets = component
                .symbol
                .pins
                .iter()
                .map(|pin| {
                    (
                        pin.number.as_str(),
                        pin_nets[&(component.id, pin.number.clone())].clone(),
                    )
                })
                .collect();
            let child = child_parts.get(&component.id).copied();
            if repeated.is_some()
                && let Some((sheet, slot)) = child
                && slot_definitions
                    .insert(slot, definition)
                    .is_some_and(|other| other != definition)
            {
                return Err(format!(
                    "KiCad export cannot preserve the footprint of {} on repeated sheet '{}': shared symbol slot {slot} needs one footprint definition",
                    component.reference, sheet.name
                ));
            }
            parts.push(Part {
                component,
                placement,
                definition,
                nets,
                child,
            });
        }
        if parts.is_empty() {
            return Err("KiCad export needs a schematic with placed PCB components".into());
        }
        let mut board = document.board.clone();
        board.try_fill_zones(&netlist)?;
        let connectivity = board.connectivity(&netlist);
        let mut track_nets = vec![None; board.tracks.len()];
        let mut via_nets = vec![None; board.vias.len()];
        for (index, item) in connectivity.items.iter().enumerate() {
            let island = connectivity.islands[index];
            let nets = &connectivity.island_nets[island];
            if nets.len() > 1 {
                return Err(format!(
                    "PCB copper near {:?} joins multiple nets {nets:?}",
                    item.shape.center()
                ));
            }
            let name = connectivity.island_net(island).unwrap_or("");
            let net = match item.owner {
                CopperRef::Track { track, .. } => &mut track_nets[track],
                CopperRef::Via(via) => &mut via_nets[via],
                CopperRef::Pad { .. } | CopperRef::Drawing { .. } => continue,
            };
            if net.replace(name).is_some_and(|old| old != name) {
                return Err(format!(
                    "PCB copper near {:?} has inconsistent net ownership",
                    item.shape.center()
                ));
            }
        }
        Ok(Self {
            edition,
            stem,
            document,
            hierarchy,
            repeated,
            class_labels,
            definitions,
            parts,
            track_nets: track_nets
                .into_iter()
                .map(|net| net.unwrap_or("").to_owned())
                .collect(),
            via_nets: via_nets
                .into_iter()
                .map(|net| net.unwrap_or("").to_owned())
                .collect(),
        })
    }
}

fn portable_stem(stem: &str) -> bool {
    if stem.is_empty()
        || stem.len() > 120
        || stem.trim() != stem
        || stem.ends_with('.')
        || stem
            .chars()
            .any(|c| c.is_control() || "/\\:<>|\"?*".contains(c))
    {
        return false;
    }
    let base = stem.split('.').next().unwrap_or("").to_ascii_uppercase();
    !matches!(base.as_str(), "" | "CON" | "AUX" | "PRN" | "NUL")
        && !(base.len() == 4
            && (base.starts_with("COM") || base.starts_with("LPT"))
            && matches!(base.as_bytes()[3], b'1'..=b'9'))
}

fn definition_name(component: &Component, names: &mut BTreeSet<String>) -> String {
    let leaf = component.symbol.library_id.rsplit(':').next().unwrap_or("");
    let base: String = leaf
        .chars()
        .take(90)
        .map(|c| {
            if c.is_ascii_alphanumeric() || "-_".contains(c) {
                c
            } else {
                '_'
            }
        })
        .collect();
    let base = if base.is_empty() { "Part" } else { &base };
    for ordinal in 1.. {
        let name = if ordinal == 1 {
            base.to_owned()
        } else {
            format!("{base}_{ordinal}")
        };
        if portable_stem(&name) && names.insert(name.to_ascii_lowercase()) {
            return name;
        }
    }
    unreachable!()
}

fn write_settings(stem: &str, board: &crate::board::Board, edition: Edition) -> String {
    let rules: &DesignRules = &board.rules;
    let mm = |um| f64::from(um) / 1000.;
    let mut settings = json!({
        "meta": { "filename": format!("{stem}.kicad_pro"), "version": 1 },
        "board": { "design_settings": { "rules": {
            "min_clearance": mm(rules.clearance),
            "min_copper_edge_clearance": mm(rules.edge_clearance),
            "min_hole_clearance": mm(rules.hole_to_copper_clearance),
            "min_hole_to_hole": mm(rules.min_hole_spacing),
            "min_via_annular_width": mm(rules.min_annular_ring),
        }}},
        "net_settings": {
            "classes": [{
                "name": "Default",
                "clearance": mm(rules.clearance),
                "track_width": mm(rules.track_width),
                "via_diameter": mm(rules.via_diameter),
                "via_drill": mm(rules.via_drill),
            }],
            "meta": { "version": 4 },
            "netclass_assignments": null,
            "netclass_patterns": [],
        },
    });
    if edition == Edition::Nine {
        // KiCad 9 requires this field when reading a revision-4 net class.
        settings["net_settings"]["classes"][0]["priority"] = json!(i32::MAX);
    }
    if edition == Edition::Ten && !rules.net_classes.is_empty() {
        settings["net_settings"]["meta"]["version"] = json!(5);
    }
    for (key, value) in [
        ("min_track_width", rules.min_track_width),
        ("min_via_diameter", rules.min_via_diameter),
        ("min_through_hole_diameter", rules.min_through_hole_diameter),
        ("min_silk_clearance", (rules.silk_clearance != 0).then_some(rules.silk_clearance)),
    ] {
        if let Some(value) = value {
            settings["board"]["design_settings"]["rules"][key] = json!(mm(value));
        }
    }
    project_net_classes::write_settings(&mut settings, rules);
    for (key, value) in &board.kept.rules {
        settings["board"]["design_settings"]["rules"][key] = value.clone();
    }
    for class in settings["net_settings"]["classes"].as_array_mut().into_iter().flatten() {
        let kept = class["name"].as_str().and_then(|name| board.kept.classes.get(name));
        for (key, value) in kept.into_iter().flatten() {
            class[key] = value.clone();
        }
    }
    format!("{settings:#}\n")
}

fn write_custom_rules(document: &Document) -> String {
    use std::fmt::Write;
    let mut out = String::from("(version 1)\n");
    let rules = &document.board.rules;
    for (index, rule) in rules.custom.iter().enumerate() {
        for kept in rules.unenforced.iter().filter(|kept| kept.after == index) {
            writeln!(out, "{}", kept.text).unwrap();
        }
        let constraint = match rule.constraint {
            CustomConstraint::TrackWidth => "track_width",
            CustomConstraint::ViaDiameter => "via_diameter",
            CustomConstraint::Clearance => "clearance",
        };
        let expression = match &rule.condition {
            RuleCondition::Track => "A.Type == 'Track'".to_owned(),
            RuleCondition::TrackEnclosedBy { area } => format!("A.Type == 'Track' && A.enclosedByArea('{area}')"),
            RuleCondition::ThroughViaHoleAtMost { diameter } => {
                format!("A.Type == 'Via' && A.Via_Type == 'Through' && A.Hole <= {}mm", mm(*diameter))
            }
            RuleCondition::Expression { text, .. } => text.clone(),
        };
        writeln!(out, "(rule {}", quoted(&rule.name)).unwrap();
        if let Some(layer) = rule.layer {
            writeln!(out, "  (layer {})", quoted(&layer_name(layer, document.board.layer_count))).unwrap();
        }
        match rule.layers {
            Some(RuleLayers::Outer) => writeln!(out, "  (layer outer)").unwrap(),
            Some(RuleLayers::Inner) => writeln!(out, "  (layer inner)").unwrap(),
            None => {}
        }
        writeln!(out, "  (condition {})", quoted(&expression)).unwrap();
        writeln!(out, "  (constraint {constraint} (min {}mm)))", mm(rule.minimum)).unwrap();
    }
    for kept in rules.unenforced.iter().filter(|kept| kept.after == rules.custom.len()) {
        writeln!(out, "{}", kept.text).unwrap();
    }
    out
}

fn library_table(kind: &str, path: &str) -> String {
    format!(
        "({kind}_lib_table\n  (version 7)\n  (lib (name \"{LIBRARY}\") (type \"KiCad\") (uri \"${{KIPRJMOD}}/{path}\") (options \"\") (descr \"\"))\n)\n"
    )
}

fn quoted(value: &str) -> String {
    let mut out = String::with_capacity(value.len() + 2);
    out.push('"');
    for c in value.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            _ => out.push(c),
        }
    }
    out.push('"');
    out
}

fn xy(point: Point) -> String {
    format!("{} {}", mm(point.x), mm(point.y))
}

fn mm(um: i32) -> String {
    let magnitude = um.unsigned_abs();
    let sign = if um < 0 { "-" } else { "" };
    format!("{sign}{}.{:03}", magnitude / 1000, magnitude % 1000)
}

fn angle(turns: u8) -> u16 {
    (4 - u16::from(turns)) % 4 * 90
}

/// Preserve native UUIDs for schematic occurrences. Allocate the remaining
/// file-local identifiers from a reserved range, skipping any native IDs.
struct Ids {
    native: BTreeSet<Uuid>,
    next: u128,
}

impl Ids {
    fn new(document: &Document) -> Self {
        let mut native: BTreeSet<_> = document.components.iter().map(|part| part.id).collect();
        native.extend(document.board.zones.iter().filter(|zone| {
            document.board.explicit_zone_priorities(zone.layer)
        }).map(|zone| zone.id));
        native.extend(document.board.rule_areas.iter().map(|area| area.id));
        if let Some(hierarchy) = &document.hierarchy {
            native.extend([hierarchy.root, hierarchy.child.id]);
            native.extend(
                hierarchy
                    .child
                    .symbol
                    .pins
                    .iter()
                    .chain(&hierarchy.child.ports)
                    .map(|port| port.id),
            );
        }
        if let Some(repeated) = &document.repeated_hierarchy {
            native.extend([repeated.root, repeated.child.id]);
            native.extend(repeated.child.slots.keys().copied());
            native.extend(repeated.child.ports.iter().map(|port| port.id));
            for instance in &repeated.instances {
                native.insert(instance.id);
                native.extend(instance.symbol.pins.iter().map(|pin| pin.id));
            }
        }
        Self {
            native,
            next: 0xa39f_9417_d622_8c0a_aafe_0000_0000_0000,
        }
    }

    fn next(&mut self) -> Uuid {
        loop {
            let id = Uuid::from_u128(self.next);
            self.next += 1;
            if !self.native.contains(&id) {
                return id;
            }
        }
    }
}
