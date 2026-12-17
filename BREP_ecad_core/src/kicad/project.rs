//! A bounded subset of editable KiCad project import. The host provides the real
//! assembly occurrence for each imported part before the sheet can be bound.

use super::{Expr, FootprintFrame, parse, project_net_classes, resolve};
use crate::board::{Board, CopperRef, DesignRules, Footprint, Placement, Track, Via, Zone};
use crate::hierarchy::repeated::SymbolSlot;
use crate::hierarchy::{ImportedNetName, Page};
use crate::{Document, DocumentKind, Label, PartSource, Point, Symbol, Terminal, Uuid, Wire};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

mod hierarchy_source;
mod outline;
mod saved_defaults;
mod stackup;
pub(super) use stackup::matches_implicit_stack;

/// One thing a project holds that the import cannot carry: the file, the item
/// in it and the reason, as the import's refusal names it.
#[derive(Clone, Debug, PartialEq, serde::Serialize)]
pub struct Refusal {
    pub file: String,
    pub item: String,
    pub reason: String,
}

/// Every refusal in a project, found in one pass, and the warnings an import
/// would show. Empty `refusals` means the project imports.
#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct Check {
    pub refusals: Vec<Refusal>,
    pub warnings: Vec<String>,
}

/// How the reader treats a refusal: an import stops at the first one with its
/// message unchanged; a check records it and reads on.
#[derive(Default)]
struct Refusals {
    collect: bool,
    list: Vec<Refusal>,
}

impl Refusals {
    fn note<T>(
        &mut self,
        file: &str,
        item: impl FnOnce() -> String,
        result: Result<T, String>,
    ) -> Result<Option<T>, String> {
        match result {
            Ok(value) => Ok(Some(value)),
            Err(reason) if self.collect => {
                self.list.push(Refusal {
                    file: file.to_owned(),
                    item: item(),
                    reason,
                });
                Ok(None)
            }
            Err(reason) => Err(reason),
        }
    }
}

/// A short name for a file item: its kind, reference and position.
fn describe(item: &Expr) -> String {
    let mut text = item.head().to_owned();
    if let Ok(reference) = property(item, "Reference") {
        text = format!("{text} {reference}");
    } else if !item.arg(1).is_empty() {
        text = format!("{text} '{}'", item.arg(1));
    }
    if let Some(at) = item.child("at").or_else(|| item.child("start")) {
        text = format!("{text} at ({}, {})", at.arg(1), at.arg(2));
    }
    text
}

pub struct Part {
    pub reference: String,
    pub value: String,
    pub symbol: Symbol,
    pub footprint: Footprint,
    page: Page,
    slot: Option<Uuid>,
    sheet_at: Point,
    sheet_rotation: u8,
    board_at: Point,
    board_rotation: u8,
    board_bottom: bool,
    pad_nets: BTreeMap<String, String>,
}

pub struct Project {
    pub parts: Vec<Part>,
    document: Document,
    track_nets: Vec<String>,
    via_nets: Vec<String>,
    /// Things the import read but does not carry, each named for the user.
    pub warnings: Vec<String>,
}

impl Project {
    /// Bind the staged PCB to occurrences created by the host's Add component
    /// path. The returned document has passed both electrical and board checks.
    pub fn bind(
        mut self,
        mut insert: impl FnMut(&Part) -> Result<(String, PartSource), String>,
    ) -> Result<Document, String> {
        let mut expected = BTreeMap::new();
        for part in self.parts {
            let (occurrence, source) = insert(&part)?;
            let id = self.document.place_assembly_component(
                &occurrence,
                source,
                part.symbol,
                Some(part.footprint.clone()),
                Some(part.reference.clone()),
                part.sheet_at,
                part.sheet_rotation,
            )?;
            match part.page {
                Page::Root => {}
                Page::Child => {
                    self.document
                        .hierarchy
                        .as_mut()
                        .unwrap()
                        .child
                        .components
                        .insert(id);
                }
                Page::Instance(instance) => {
                    let hierarchy = self.document.repeated_hierarchy.as_mut().unwrap();
                    let instance = hierarchy
                        .all_instances_mut()
                        .find(|page| page.id == instance)
                        .unwrap();
                    instance
                        .components
                        .insert(part.slot.expect("a repeated part has a template slot"), id);
                }
            }
            self.document.set_value(&[id], &part.value);
            self.document.board.placements.push(Placement {
                component: id,
                footprint: part.footprint,
                at: part.board_at,
                rotation: part.board_rotation,
                bottom: part.board_bottom,
            });
            for (pin, net) in part.pad_nets {
                expected.insert((id, pin), net);
            }
        }
        if let Some(root) = self.document.schematic_page(Page::Root) {
            attach_page(&mut self.document.wires, &mut self.document.labels, &root);
            if let Some(drawing) = self.document.schematic_page(Page::Child) {
                let child = &mut self.document.hierarchy.as_mut().unwrap().child;
                attach_page(&mut child.wires, &mut child.labels, &drawing);
            } else if let Some(hierarchy) = &self.document.repeated_hierarchy {
                // Attach each file's drawing once, on its first sheet.
                let drawn: Vec<_> = hierarchy
                    .files()
                    .filter_map(|(_, instances)| instances.first())
                    .map(|instance| Page::Instance(instance.id))
                    .collect();
                for page in drawn {
                    let drawing = self
                        .document
                        .schematic_page(page)
                        .expect("the shared child has a drawn instance");
                    let mut attached = drawing.clone();
                    attach_page(&mut attached.wires, &mut attached.labels, &drawing);
                    self.document.apply_schematic_page(page, attached, None)?;
                }
            }
        } else {
            let mut wires = std::mem::take(&mut self.document.wires);
            let mut labels = std::mem::take(&mut self.document.labels);
            // Labels attach to component terminals; the lookup reads component pins.
            attach_page(&mut wires, &mut labels, &self.document);
            self.document.wires = wires;
            self.document.labels = labels;
        }
        self.document.validate()?;
        let mut declared = BTreeSet::new();
        let schematic = self.document.netlist();
        for net in &schematic.nets {
            if net.pins.is_empty() {
                continue;
            }
            let first = &net.pins[0];
            let expected_name = expected
                .get(&(first.component_id, first.number.clone()))
                .ok_or_else(|| {
                    format!(
                        "{} pin {} has no numbered board pad",
                        first.reference, first.number
                    )
                })?;
            for pin in &net.pins {
                if expected.get(&(pin.component_id, pin.number.clone())) != Some(expected_name) {
                    return Err(format!(
                        "schematic and PCB disagree on the net of {} pin {}",
                        pin.reference, pin.number
                    ));
                }
            }
            if expected_name.is_empty() {
                if net.pins.len() != 1 {
                    return Err(format!(
                        "PCB has no net for the connected schematic pins at {}.{}",
                        first.reference, first.number
                    ));
                }
                continue;
            }
            if !declared.insert(expected_name.clone()) {
                return Err(format!(
                    "PCB net '{expected_name}' joins separate schematic nets"
                ));
            }
            let imported_names = if let Some(hierarchy) = &mut self.document.repeated_hierarchy {
                Some(&mut hierarchy.imported_net_names)
            } else {
                self.document
                    .hierarchy
                    .as_mut()
                    .map(|hierarchy| &mut hierarchy.imported_net_names)
            };
            if let Some(imported_names) = imported_names {
                if net.name != *expected_name {
                    if !net.labels.is_empty() || !net.name.starts_with("N$") {
                        return Err(format!(
                            "schematic net '{}' disagrees with PCB net '{expected_name}' at {} pin {}",
                            net.name, first.reference, first.number
                        ));
                    }
                    let mut terminals = net
                        .pins
                        .iter()
                        .map(|pin| Terminal {
                            component: pin.component_id,
                            pin: pin.number.clone(),
                        })
                        .collect::<Vec<_>>();
                    terminals.sort_by(|a, b| (a.component, &a.pin).cmp(&(b.component, &b.pin)));
                    imported_names.push(ImportedNetName {
                        terminals,
                        name: expected_name.clone(),
                    });
                }
                continue;
            }
            if !net.labels.is_empty()
                && (net.labels.len() != 1 || !net.labels.contains(expected_name))
            {
                return Err(format!(
                    "schematic labels {:?} disagree with PCB net '{expected_name}'",
                    net.labels
                ));
            }
            if net.labels.is_empty() {
                self.document.set_net_flag(
                    Terminal {
                        component: first.component_id,
                        pin: first.number.clone(),
                    },
                    expected_name,
                )?;
            }
        }
        self.document.validate()?;
        let netlist = self.document.netlist();
        if !self.document.board.rules.net_class_of.is_empty() {
            let terminals = netlist.nets.iter().filter(|net| !net.pins.is_empty());
            let names = terminals.map(|net| net.name.as_str()).collect();
            project_net_classes::export_labels(&self.document, &names)?;
        }
        check_copper(
            &self.document.board,
            &netlist,
            &self.track_nets,
            &self.via_nets,
        )?;
        self.document.board.try_fill_zones(&netlist)?;
        check_copper(
            &self.document.board,
            &netlist,
            &self.track_nets,
            &self.via_nets,
        )?;
        Ok(self.document)
    }
}

fn attach_page(wires: &mut [Wire], labels: &mut [Label], drawing: &Document) {
    for wire in wires {
        wire.start = drawing.net_terminal_at(wire.a);
        wire.end = drawing.net_terminal_at(wire.b);
    }
    for label in labels {
        label.terminal = drawing.net_terminal_at(label.at);
    }
}

fn check_copper(
    board: &Board,
    netlist: &crate::Netlist,
    tracks: &[String],
    vias: &[String],
) -> Result<(), String> {
    let connectivity = board.connectivity(netlist);
    for (i, item) in connectivity.items.iter().enumerate() {
        let island = connectivity.islands[i];
        if connectivity.island_nets[island].len() > 1 {
            return Err(format!(
                "board copper joins different schematic nets near {:?}",
                item.shape.center()
            ));
        }
        let expected = match item.owner {
            CopperRef::Track { track, .. } => Some(&tracks[track]),
            CopperRef::Via(via) => vias.get(via),
            CopperRef::Pad { .. } => None,
        };
        if let Some(net) = expected
            && connectivity.island_net(island).unwrap_or("") != net
        {
            return Err(format!(
                "board copper near {:?} cannot retain its declared net '{net}'",
                item.shape.center()
            ));
        }
    }
    Ok(())
}

fn field<'a>(node: &'a Expr, key: &str) -> Result<&'a str, String> {
    let value = node.required(key)?.arg(1);
    if value.is_empty() {
        return Err(format!("Missing {key} value in {}", node.head()));
    }
    Ok(value)
}

fn xy(node: &Expr) -> Result<Point, String> {
    Ok(Point::new(um(node.number(1)?), um(node.number(2)?)))
}

fn um(value: f64) -> i32 {
    (value * 1000.).round() as i32
}

fn rotation(at: &Expr) -> Result<u8, String> {
    if at.arg(3).is_empty() {
        return Ok(0);
    }
    let angle = at.number(3)?;
    let turns = angle / 90.;
    if turns != turns.round() {
        return Err(format!(
            "placement rotation {angle}° needs arbitrary-angle support"
        ));
    }
    Ok((-(turns as i32)).rem_euclid(4) as u8)
}

fn property<'a>(node: &'a Expr, name: &str) -> Result<&'a str, String> {
    node.list()
        .iter()
        .find(|e| e.head() == "property" && e.arg(1) == name)
        .map(|e| e.arg(2))
        .ok_or_else(|| format!("{} has no {name} property", node.head()))
}

fn unsupported(node: &Expr, context: &str) -> String {
    format!("unsupported {context} capability '{}'", node.head())
}

/// The KiCad major version whose rules read a schematic with this format stamp.
/// KiCad saves each file in its own editor's format, so a project may mix them.
pub(super) fn schematic_edition(stamp: &str) -> Option<u8> {
    match stamp {
        "20250114" => Some(9),
        "20260306" => Some(10),
        _ => None,
    }
}

/// Classify the root schematic and the board separately; the board's edition
/// governs how the board and its saved settings are read.
fn revision(schematic: &Expr, pcb: &Expr) -> Result<u8, String> {
    let sch = field(schematic, "version")?;
    let board = field(pcb, "version")?;
    let board_edition = match board {
        "20241229" => Some(9),
        "20260206" => Some(10),
        _ => None,
    };
    match (schematic_edition(sch), board_edition) {
        (Some(_), Some(edition)) => Ok(edition),
        _ => Err(format!(
            "unsupported KiCad project revisions (schematic {sch}, PCB {board}); choose a qualified KiCad 9 or 10 project"
        )),
    }
}

/// Parse the supported subset (one or more sheets, a rigid stack of an even number of copper layers up to 32) from three UTF-8 files.
pub fn read(title: &str, settings: &str, schematic: &str, pcb: &str) -> Result<Project, String> {
    read_with_child(title, settings, schematic, pcb, |name| {
        Err(format!(
            "Child schematic '{name}' requires the project file location"
        ))
    })
}

pub fn read_with_child(
    title: &str,
    settings: &str,
    schematic: &str,
    pcb: &str,
    mut read_child: impl FnMut(&str) -> Result<String, String>,
) -> Result<Project, String> {
    read_with_children(title, settings, schematic, pcb, |name| {
        let portable = name.replace('\\', "/");
        Ok(ChildSchematic {
            path: Path::new(&portable)
                .components()
                .filter(|component| *component != std::path::Component::CurDir)
                .collect(),
            text: read_child(name)?,
        })
    })
}

#[derive(Debug)]
pub struct ChildSchematic {
    /// The file's canonical identity from the importing host.
    pub path: PathBuf,
    pub text: String,
}

/// Resolve every declared child through the host's authorized project directory.
pub fn read_with_children(
    title: &str,
    settings: &str,
    schematic: &str,
    pcb: &str,
    read_child: impl FnMut(&str) -> Result<ChildSchematic, String>,
) -> Result<Project, String> {
    read_project(title, settings, schematic, pcb, read_child, &mut Refusals::default())
}

/// Read the project as [`read_with_children`] does, but list every refusal
/// (file, item, reason) instead of stopping at the first, then try the
/// binding checks when nothing was refused. A refusal the reader cannot read
/// past (a file that does not parse) ends the list.
pub fn check_with_children(
    title: &str,
    settings: &str,
    schematic: &str,
    pcb: &str,
    read_child: impl FnMut(&str) -> Result<ChildSchematic, String>,
) -> Check {
    let mut refusals = Refusals {
        collect: true,
        list: Vec::new(),
    };
    let result = read_project(title, settings, schematic, pcb, read_child, &mut refusals);
    let mut check = Check {
        refusals: refusals.list,
        warnings: Vec::new(),
    };
    let refusal = |item: &str, reason| Refusal {
        file: format!("{title}.kicad_pro"),
        item: item.to_owned(),
        reason,
    };
    match result {
        Err(reason) => check.refusals.push(refusal("project", reason)),
        Ok(project) => {
            check.warnings = project.warnings.clone();
            if check.refusals.is_empty() {
                let mut number = 0;
                let bound = project.bind(|part| {
                    number += 1;
                    Ok((
                        format!("CHECK{number}"),
                        PartSource {
                            key: part.reference.clone(),
                            signature: "check".into(),
                            instance: None,
                        },
                    ))
                });
                if let Err(reason) = bound {
                    check.refusals.push(refusal("assembly", reason));
                }
            }
        }
    }
    check
}

fn read_project(
    title: &str,
    settings: &str,
    schematic: &str,
    pcb: &str,
    read_child: impl FnMut(&str) -> Result<ChildSchematic, String>,
    refusals: &mut Refusals,
) -> Result<Project, String> {
    let pro_file = format!("{title}.kicad_pro");
    let sch_file = format!("{title}.kicad_sch");
    let pcb_file = format!("{title}.kicad_pcb");
    let settings: Value =
        serde_json::from_str(settings).map_err(|e| format!("invalid .kicad_pro JSON: {e}"))?;
    refusals.note(&pro_file, || "schematic settings".into(), hierarchy_source::check_project_settings(&settings))?;
    let settings_revision = settings.pointer("/meta/version").and_then(Value::as_u64);
    if !matches!(settings_revision, Some(1 | 3)) {
        refusals.note(&pro_file, || "meta.version".into(), Err::<(), _>(format!(
            "unsupported KiCad .kicad_pro settings revision {}",
            settings["meta"]["version"]
        )))?;
    }
    let schematic = parse(schematic).map_err(|e| format!(".kicad_sch: {e}"))?;
    let pcb = parse(pcb).map_err(|e| format!(".kicad_pcb: {e}"))?;
    if schematic.head() != "kicad_sch" || pcb.head() != "kicad_pcb" {
        return Err("expected one .kicad_sch and one .kicad_pcb".into());
    }
    // A check reads an unknown board revision with the newest rules.
    let version = refusals
        .note(&pcb_file, || "version".into(), revision(&schematic, &pcb))?
        .unwrap_or(if field(&pcb, "version")? == "20241229" { 9 } else { 10 });
    let mut document = Document::new(DocumentKind::Schematic);
    document.title = title.to_owned();
    let hierarchy = hierarchy_source::read(&schematic, title, read_child);
    // Parts on child sheets that cannot be read have no schematic occurrence;
    // the check names the sheets once instead of every footprint on them.
    let children_refused =
        hierarchy.is_err() && schematic.list().iter().any(|item| item.head() == "sheet");
    let hierarchy = refusals.note(&sch_file, || "hierarchy".into(), hierarchy)?.flatten();
    let child_sources = hierarchy.map_or_else(Vec::new, |source| {
        match source.layout {
            hierarchy_source::Layout::Single(hierarchy) => document.hierarchy = Some(hierarchy),
            hierarchy_source::Layout::Repeated(hierarchy) => {
                document.repeated_hierarchy = Some(hierarchy)
            }
        }
        source.schematics
    });
    let repeated = document.repeated_hierarchy.is_some();
    let has_hierarchy = !child_sources.is_empty();
    // Each instance page reads its own file; the first sheet of a file draws it.
    let mut file_of_page = BTreeMap::new();
    let mut drawn_pages = BTreeSet::new();
    if let Some(hierarchy) = &document.repeated_hierarchy {
        for (index, (_, instances)) in hierarchy.files().enumerate() {
            drawn_pages.extend(instances.first().map(|sheet| Page::Instance(sheet.id)));
            file_of_page.extend(instances.iter().map(|sheet| (Page::Instance(sheet.id), index)));
        }
    }
    let root_path = format!("/{}", field(&schematic, "uuid")?);
    let nets = refusals
        .note(&pcb_file, || "net table".into(), board_nets(&pcb, version))?
        .unwrap_or_default();
    let (mut board, track_nets, via_nets, stack_warnings) =
        read_board(&pcb, &nets, &settings, version, refusals, [&pro_file, &pcb_file])?;
    let warnings = saved_defaults::other_edition_defaults(&settings, version)
        .into_iter()
        .chain(copper_layer_settings(&pcb))
        .chain(stack_warnings)
        .collect();
    let mut footprints = BTreeMap::new();
    let mut footprints_by_path = BTreeMap::new();
    for node in pcb.list().iter().filter(|e| e.head() == "footprint") {
        let Some(reference) = refusals.note(&pcb_file, || describe(node), property(node, "Reference"))? else {
            continue;
        };
        if footprints.insert(reference, node).is_some() {
            refusals.note(&pcb_file, || describe(node), Err::<(), _>(format!("PCB footprint {reference} appears twice")))?;
            continue;
        }
        if repeated {
            let path = field(node, "path")?;
            let relative = path
                .strip_prefix(&root_path)
                .filter(|path| path.starts_with('/'))
                .unwrap_or(path);
            if let Some(other) = footprints_by_path.insert(relative, reference) {
                return Err(format!(
                    "PCB footprints {other} and {reference} share instance path '{path}'"
                ));
            }
        }
    }
    let children: Vec<_> = document
        .schematic_children()
        .map(|child| (child.page, child.id, child.name.to_owned()))
        .collect();
    drawn_pages.extend(children.first().map(|(page, _, _)| *page));
    let pages = std::iter::once((Page::Root, None, None)).chain(
        children
            .into_iter()
            .map(|(page, id, name)| (page, Some(id), Some(name))),
    );
    let mut parts = Vec::new();
    for (page, id, child_name) in pages {
        let relative_path = id.map_or_else(String::new, |id| format!("/{id}"));
        let full_path = format!("{root_path}{relative_path}");
        let page_source = if page == Page::Root {
            &schematic
        } else {
            &child_sources[file_of_page.get(&page).copied().unwrap_or(0)]
        };
        let draw_page = page == Page::Root || drawn_pages.contains(&page);
        let page_file = match &child_name {
            Some(name) => format!("{sch_file} sheet '{name}'"),
            None => sch_file.clone(),
        };
        let mut slots = BTreeMap::new();
        let mut page_wires = Vec::new();
        let mut page_junctions = BTreeSet::new();
        let mut page_labels = Vec::new();
        let mut global_labels = BTreeSet::new();
        let lib = page_source.required("lib_symbols")?;
        let mut defs = BTreeMap::new();
        for symbol in lib.list().iter().skip(1) {
            if symbol.head() != "symbol"
                || symbol.arg(1).is_empty()
                || defs.insert(symbol.arg(1), symbol).is_some()
            {
                refusals.note(&page_file, || format!("lib_symbols {}", describe(symbol)), Err::<(), _>(
                    "invalid or duplicate embedded schematic symbol".into(),
                ))?;
            }
        }
        for item in page_source.list().iter().skip(1) {
            let result = (|| -> Result<(), String> {
                match item.head() {
                    "version" | "generator" | "generator_version" | "uuid" | "paper"
                    | "title_block" | "lib_symbols" | "sheet_instances" | "embedded_fonts" => {}
                    "wire" if draw_page => {
                        let pts = item.required("pts")?;
                        if pts.list().len() != 3 {
                            return Err("schematic wire needs two endpoints".into());
                        }
                        let a = xy(&pts.list()[1])?;
                        let b = xy(&pts.list()[2])?;
                        page_wires.push(Wire::new(a, b));
                    }
                    "junction" if draw_page => {
                        page_junctions.insert(xy(item.required("at")?)?);
                    }
                    "label" | "global_label" => {
                        let local = item.head() == "label";
                        let name = item.arg(1);
                        if let Some(class) = project_net_classes::label_class(item)? {
                            let net = project_net_classes::net_name(name, local, child_name.as_deref());
                            project_net_classes::add_assignment(
                                &mut board.rules.net_class_of,
                                net,
                                class,
                            )?;
                        }
                        if !draw_page {
                            return Ok(());
                        }
                        let at = item.required("at")?;
                        let id = Uuid::new_v4();
                        if item.head() == "global_label" {
                            global_labels.insert(id);
                        }
                        page_labels.push(Label {
                            flag: false,
                            id,
                            name: if item.head() == "label" && !has_hierarchy {
                                format!("/{}", item.arg(1))
                            } else {
                                item.arg(1).to_owned()
                            },
                            at: xy(at)?,
                            rotation: rotation(at)?,
                            terminal: None,
                        });
                    }
                    "wire" | "junction" => {}
                    "hierarchical_label" if project_net_classes::label_class(item)?.is_some() => {
                        return Err(format!(
                            "KiCad hierarchical label '{}' has an unsupported net class field",
                            item.arg(1)
                        ));
                    }
                    "symbol" => {
                        let template_reference = property(item, "Reference")?;
                        let id = field(item, "uuid")?;
                        let name = if repeated {
                            let record = hierarchy_source::instance_record(
                                item,
                                title,
                                &full_path,
                                template_reference,
                            )?;
                            let name = field(record, "reference")?;
                            if field(record, "unit")? != "1" {
                                return Err(format!(
                                    "{name}: KiCad instance '{full_path}' needs unit 1"
                                ));
                            }
                            let key = format!("{relative_path}/{id}");
                            let found = footprints_by_path.remove(key.as_str()).ok_or_else(|| {
                                format!(
                                    "{name}: no PCB footprint for schematic instance '{full_path}/{id}'"
                                )
                            })?;
                            if found != name {
                                return Err(format!(
                                    "{name}: PCB footprint {found} has this schematic instance path '{full_path}/{id}'"
                                ));
                            }
                            name
                        } else {
                            template_reference
                        };
                        let footprint = footprints.remove(name).ok_or_else(|| {
                            format!("{name}: schematic part has no placed PCB footprint")
                        })?;
                        let mut symbol =
                            resolve(field(item, "lib_id")?, "", &defs, &mut BTreeSet::new())
                                .map_err(|e| format!("{name}: {e}"))?;
                        symbol.library_id = field(item, "lib_id")?.to_owned();
                        if symbol.power_net.is_some()
                            || name.starts_with('#')
                            || symbol.unit_count != 1
                            || item.child("mirror").is_some()
                            || item.child("dnp").is_some_and(|v| v.arg(1) == "yes")
                            || item.child("on_board").is_some_and(|v| v.arg(1) == "no")
                            || item.child("in_bom").is_some_and(|v| v.arg(1) == "no")
                            || item.child("unit").is_some_and(|v| v.arg(1) != "1")
                        {
                            return Err(format!(
                                "{name}: this slice needs a single-unit unmirrored physical symbol placed on the board"
                            ));
                        }
                        let path = field(footprint, "path")?;
                        if path != format!("{full_path}/{id}")
                            && path != format!("{relative_path}/{id}")
                        {
                            return Err(format!(
                                "{name}: PCB footprint path {path} does not match schematic symbol {id}"
                            ));
                        }
                        let mut part =
                            read_part(item, footprint, name, symbol, &nets, board.layer_count)?;
                        part.page = page;
                        if matches!(page, Page::Instance(_)) {
                            let slot = id.parse().map_err(|_| {
                                format!("{name}: invalid KiCad template symbol UUID '{id}'")
                            })?;
                            let pose = SymbolSlot {
                                at: part.sheet_at,
                                rotation: part.sheet_rotation,
                            };
                            if slots.insert(slot, pose).is_some() {
                                return Err(format!(
                                    "{name}: duplicate KiCad template symbol UUID '{id}'"
                                ));
                            }
                            part.slot = Some(slot);
                        }
                        parts.push(part);
                    }
                    "sheet" if page == Page::Root && has_hierarchy => {}
                    "hierarchical_label" if page != Page::Root => {}
                    "hierarchical_label" => {
                        return Err("A hierarchical label needs an imported child sheet".into());
                    }
                    _ => return Err(unsupported(item, "schematic")),
                }
                Ok(())
            })();
            refusals.note(&page_file, || describe(item), result)?;
        }
        match page {
            Page::Root => {
                document.wires = page_wires;
                document.junctions = page_junctions;
                document.labels = page_labels;
                if let Some(hierarchy) = &mut document.hierarchy {
                    hierarchy.root_global_labels = global_labels;
                } else if let Some(hierarchy) = &mut document.repeated_hierarchy {
                    hierarchy.root_global_labels = global_labels;
                }
            }
            Page::Child => {
                let child = &mut document.hierarchy.as_mut().unwrap().child;
                child.wires = page_wires;
                child.junctions = page_junctions;
                child.labels = page_labels;
                child.global_labels = global_labels;
            }
            Page::Instance(id) if draw_page => {
                let (child, _) = document
                    .repeated_hierarchy
                    .as_mut()
                    .and_then(|hierarchy| hierarchy.file_of_mut(id))
                    .expect("an imported child sheet instance");
                child.slots = slots;
                child.wires = page_wires;
                child.junctions = page_junctions;
                child.labels = page_labels;
                child.global_labels = global_labels;
            }
            Page::Instance(_) => {}
        }
    }
    if !children_refused {
        for (name, node) in &footprints {
            refusals.note(&pcb_file, || describe(node), Err::<(), _>(format!(
                "{name}: PCB footprint has no schematic occurrence"
            )))?;
        }
    }
    if parts.is_empty() && refusals.list.is_empty() {
        return Err("the project has no placed components".into());
    }
    if !board.rules.net_class_of.is_empty() {
        let names = parts.iter().flat_map(|part| part.pad_nets.values());
        let names = names
            .filter(|name| !name.is_empty())
            .map(String::as_str)
            .collect();
        refusals.note(&pro_file, || "net class assignments".into(), project_net_classes::check_assignments(&board.rules, &names))?;
    }
    document.replace_board(board);
    Ok(Project {
        parts,
        document,
        track_nets,
        via_nets,
        warnings,
    })
}

fn board_nets(root: &Expr, edition: u8) -> Result<BTreeMap<String, String>, String> {
    let mut nets = BTreeMap::new();
    if edition == 9 {
        nets.insert("0".into(), String::new());
        for net in root.list().iter().filter(|e| e.head() == "net") {
            let id = net.arg(1);
            let name = net.arg(2);
            if id == "0" && name.is_empty() {
                continue;
            }
            if id.parse::<u32>().is_err()
                || name.is_empty()
                || nets.insert(id.into(), name.into()).is_some()
            {
                return Err(format!("invalid or duplicate PCB net number '{id}'"));
            }
        }
    } else if root.child("net").is_some() {
        return Err("KiCad 10 PCB uses named nets; found a legacy board net table".into());
    }
    Ok(nets)
}

fn net_of(node: &Expr, nets: &BTreeMap<String, String>) -> Result<String, String> {
    let Some(net) = node.child("net") else {
        return Ok(String::new());
    };
    if nets.is_empty() {
        return Ok(net.arg(1).to_owned());
    }
    let id = net.arg(1);
    let name = nets
        .get(id)
        .ok_or_else(|| format!("{} uses unknown PCB net {id}", node.head()))?;
    if !net.arg(2).is_empty() && net.arg(2) != name {
        return Err(format!("PCB net {id} has inconsistent names"));
    }
    Ok(name.clone())
}

fn read_part(
    item: &Expr,
    node: &Expr,
    reference: &str,
    symbol: Symbol,
    nets: &BTreeMap<String, String>,
    layer_count: u8,
) -> Result<Part, String> {
    let at = node.required("at")?;
    let board_rotation = rotation(at).map_err(|error| format!("{reference}: {error}"))?;
    let board_bottom = match field(node, "layer")? {
        "F.Cu" => false,
        "B.Cu" => true,
        layer => {
            return Err(format!(
                "{reference}: unsupported footprint layer '{layer}'"
            ));
        }
    };
    if node.child("model").is_some() {
        return Err(format!(
            "{reference}: this slice supports footprints without external 3D models"
        ));
    }
    for field in node.list().iter().skip(2) {
        match field.head() {
            "at" | "layer" | "uuid" | "path" | "sheetname" | "sheetfile" | "descr" | "tags"
            | "property" | "fp_line" | "fp_rect" | "fp_circle" | "fp_arc" | "fp_poly"
            | "fp_text" | "pad" | "embedded_fonts" => {}
            "duplicate_pad_numbers_are_jumpers" if scalar(field, "no") => {}
            "units" if single_unit_metadata(field, &symbol) => {}
            "attr"
                if field
                    .list()
                    .iter()
                    .skip(1)
                    .all(|x| matches!(x.atom(), "smd" | "through_hole")) => {}
            _ => return Err(format!("{reference}: {}", unsupported(field, "footprint"))),
        }
    }
    let mut pad_nets = BTreeMap::new();
    for pad in node.list().iter().filter(|e| e.head() == "pad") {
        let number = pad.arg(1);
        check_pad(pad, layer_count)
            .map_err(|error| format!("{reference} pad {number}: {error}"))?;
        if number.is_empty()
            || pad_nets
                .insert(number.to_owned(), net_of(pad, nets)?)
                .is_some()
        {
            return Err(format!(
                "{reference}: unsupported unnumbered or repeated PCB pad '{number}'"
            ));
        }
    }
    let frame = FootprintFrame {
        board_angle: -90. * f64::from(board_rotation),
        bottom: board_bottom,
    };
    let (footprint, warnings) =
        super::footprint_in_frame(node, frame).map_err(|error| format!("{reference}: {error}"))?;
    if !warnings.is_empty() {
        return Err(format!("{reference}: {}", warnings.join(", ")));
    }
    let pins: BTreeSet<_> = symbol.pins.iter().map(|p| p.number.as_str()).collect();
    if pins != pad_nets.keys().map(String::as_str).collect()
        || footprint.pads.len() != pad_nets.len()
    {
        return Err(format!(
            "{reference}: embedded symbol pins and PCB pad numbers differ"
        ));
    }
    let sheet_at = item.required("at")?;
    Ok(Part {
        reference: reference.to_owned(),
        value: property(item, "Value")?.to_owned(),
        page: Page::Root,
        slot: None,
        symbol,
        footprint,
        sheet_at: xy(sheet_at)?,
        sheet_rotation: rotation(sheet_at)?,
        board_at: xy(at)?,
        board_rotation,
        board_bottom,
        pad_nets,
    })
}

fn check_pad(pad: &Expr, layer_count: u8) -> Result<(), String> {
    for setting in pad.list().iter().skip(4) {
        match setting.head() {
            "at"
            | "size"
            | "layers"
            | "net"
            | "uuid"
            | "pinfunction"
            | "pintype"
            | "rect_delta"
            | "roundrect_rratio"
            | "solder_mask_margin"
            | "solder_paste_margin"
            | "options"
            | "primitives" => {}
            "drill" if setting.child("offset").is_none() => {}
            "remove_unused_layers" if setting.arg(1) == "no" => {}
            other => {
                return Err(format!(
                    "unsupported padstack or fabrication setting '{other}'"
                ));
            }
        }
    }
    let at = pad.required("at")?;
    if !at.arg(3).is_empty() {
        at.number(3)?;
    }
    let layers = pad.required("layers")?;
    let layers: BTreeSet<_> = layers.list().iter().skip(1).map(Expr::atom).collect();
    let supported = match pad.arg(2) {
        "thru_hole" => {
            let copper = (0..layer_count)
                .map(|index| crate::board::layer_name(index, layer_count))
                .collect::<Vec<_>>();
            if !layers.contains("*.Cu") && !copper.iter().all(|name| layers.contains(name.as_str()))
            {
                return Err("a through-hole pad needs copper on every layer of this stack".into());
            }
            layers.iter().all(|name| {
                matches!(*name, "*.Cu" | "*.Mask" | "F.Mask" | "B.Mask")
                    || copper.iter().any(|layer| layer.as_str() == *name)
            })
        }
        "smd" | "connect" => [("F.Cu", "F.Mask", "F.Paste"), ("B.Cu", "B.Mask", "B.Paste")]
            .into_iter()
            .any(|(copper, mask, paste)| {
                layers.contains(copper)
                    && layers
                        .iter()
                        .all(|layer| [copper, mask, paste].contains(layer))
            }),
        _ => false,
    };
    if !supported {
        return Err("unsupported pad copper, mask or paste layer set".into());
    }
    Ok(())
}

fn layer(name: &str, count: u8) -> Result<u8, String> {
    (0..count)
        .find(|index| crate::board::layer_name(*index, count) == name)
        .ok_or_else(|| format!("unsupported copper layer '{name}' on a {count}-layer board"))
}

/// The copper layer names and types the native board has no place for: a
/// user name (`(4 "In1.Cu" power "GND")`) and any type but `signal`. They do
/// not change the copper, so the import names them instead of refusing.
fn copper_layer_settings(pcb: &Expr) -> Option<String> {
    let dropped: Vec<_> = pcb
        .child("layers")?
        .list()
        .iter()
        .skip(1)
        .filter(|entry| entry.arg(1).ends_with(".Cu"))
        .flat_map(|entry| {
            let name = entry.arg(1);
            let kind = entry.arg(2);
            let user = entry.arg(3);
            [
                (kind != "signal").then(|| format!("{name} type {kind}")),
                (!user.is_empty() && user != name).then(|| format!("{name} name '{user}'")),
            ]
        })
        .flatten()
        .collect();
    (!dropped.is_empty()).then(|| {
        format!(
            "KiCad copper layer settings were not imported (the layers read as signal layers under their standard names): {}",
            dropped.join(", ")
        )
    })
}

fn read_board(
    root: &Expr,
    nets: &BTreeMap<String, String>,
    settings: &Value,
    edition: u8,
    refusals: &mut Refusals,
    [pro_file, pcb_file]: [&str; 2],
) -> Result<(Board, Vec<String>, Vec<String>, Vec<String>), String> {
    let thickness = root.required("general")?.required("thickness")?.number(1)?;
    let setup = root.required("setup")?;
    let copper_entries: Vec<_> = root
        .required("layers")?
        .list()
        .iter()
        .skip(1)
        .filter(|entry| entry.arg(1).ends_with(".Cu"))
        .collect();
    let copper: Vec<_> = copper_entries.iter().map(|entry| entry.arg(1)).collect();
    let layer_count = match u8::try_from(copper.len()) {
        Ok(count)
            if count % 2 == 0
                && (2..=crate::board::MAX_COPPER_LAYERS).contains(&count)
                && copper
                    .iter()
                    .enumerate()
                    .all(|(index, name)| *name == crate::board::layer_name(index as u8, count)) =>
        {
            count
        }
        _ => {
            refusals.note(pcb_file, || "layers".into(), Err::<(), _>(format!(
                "unsupported copper layer sequence {copper:?}; this import supports rigid stacks of an even number of copper layers from 2 to {}, named F.Cu, In1.Cu, In2.Cu ... B.Cu in stack order",
                crate::board::MAX_COPPER_LAYERS
            )))?;
            // A check reads on with the board's own copper count, so its
            // items are judged on their own merits.
            u8::try_from(copper.len()).unwrap_or(u8::MAX)
        }
    };
    let (stackup, stack_warnings) = refusals
        .note(pcb_file, || "setup stackup".into(), stackup::read(setup, thickness, layer_count))?
        .unwrap_or_default();
    let mut rules = read_rules(settings, edition, refusals, pro_file)?;
    rules.mask_expansion = 0;
    for item in setup.list().iter().skip(1) {
        let result = (|| -> Result<(), String> {
            match item.head() {
                "pad_to_mask_clearance" => rules.mask_expansion = um(item.number(1)?),
                "stackup" | "pcbplotparams" => {}
                // Opening Board Setup in KiCad 10 can materialize an empty block.
                "zone_defaults" if edition == 10 && item.list().len() == 1 => {}
                "allow_soldermask_bridges_in_footprints" | "capping" | "filling"
                    if scalar(item, "no") => {}
                "covering" | "plugging" if side_pair(item, "no") => {}
                "tenting" if side_pair(item, "no") => rules.tent_vias = false,
                "tenting" if side_pair(item, "yes") => rules.tent_vias = true,
                "tenting" if item.list().len() == 1 => rules.tent_vias = false,
                "tenting" if edition == 9 && scalar(item, "none") => rules.tent_vias = false,
                "tenting"
                    if item.list().len() == 3
                        && [(item.arg(1), item.arg(2)), (item.arg(2), item.arg(1))]
                            .contains(&("front", "back")) =>
                {
                    rules.tent_vias = true;
                }
                _ => return Err(unsupported(item, "PCB setup")),
            }
            Ok(())
        })();
        refusals.note(pcb_file, || format!("setup {}", describe(item)), result)?;
    }
    let mut board = Board {
        outline: Vec::new().into(),
        layer_count,
        stackup,
        rules,
        ..Default::default()
    };
    let mut tracks = vec![];
    let mut vias = vec![];
    let mut profile = outline::Profile::default();
    for item in root.list().iter().skip(1) {
        let result = (|| -> Result<(), String> {
            match item.head() {
                "version" | "generator" | "generator_version" | "general" | "paper" | "title_block"
                | "layers" | "setup" | "net" | "footprint" | "embedded_fonts" => {}
                kind if kind.starts_with("gr_") && field(item, "layer")? == "Edge.Cuts" => {
                    profile.add(item)?;
                }
                "segment" => {
                    let mut track = Track::new(
                        layer(field(item, "layer")?, layer_count)?,
                        um(item.required("width")?.number(1)?),
                        vec![xy(item.required("start")?)?, xy(item.required("end")?)?],
                    );
                    track.fixed_width = true;
                    board.tracks.push(track);
                    tracks.push(net_of(item, nets)?);
                }
                "via" => {
                    let span = item.required("layers")?;
                    let outer = |name: &str| matches!(name, "F.Cu" | "B.Cu");
                    let flagged = |wanted: &str| item.list().iter().skip(1).any(|flag| flag.atom() == wanted);
                    let kind = if flagged("micro") {
                        Some("microvia")
                    } else if flagged("blind")
                        || flagged("buried")
                        || (span.list().len() == 3 && !(outer(span.arg(1)) && outer(span.arg(2))))
                    {
                        Some(if outer(span.arg(1)) || outer(span.arg(2)) {
                            "blind via"
                        } else {
                            "buried via"
                        })
                    } else {
                        None
                    };
                    if let Some(kind) = kind {
                        return Err(format!(
                            "KiCad {edition} project import does not support a {kind} spanning {} to {}",
                            span.arg(1),
                            span.arg(2)
                        ));
                    }
                    if span.arg(1) != "F.Cu"
                        || span.arg(2) != "B.Cu"
                        || span.list().len() != 3
                        || item.list().iter().skip(1).any(|e| {
                            // KiCad 10 writes these explicitly when it upgrades an
                            // older via; "no" is the only board-wide value read here.
                            let unprotected = match e.head() {
                                "capping" | "filling" => scalar(e, "no"),
                                "covering" | "plugging" => side_pair(e, "no"),
                                _ => false,
                            };
                            !unprotected
                                && !matches!(
                                    e.head(),
                                    "at" | "size" | "drill" | "layers" | "net" | "uuid"
                                )
                        })
                    {
                        return Err("unsupported via span, padstack or tenting override".into());
                    }
                    board.vias.push(Via::through(
                        xy(item.required("at")?)?,
                        um(item.required("size")?.number(1)?),
                        um(item.required("drill")?.number(1)?),
                    ));
                    vias.push(net_of(item, nets)?);
                }
                "zone" => {
                    let zone = read_zone(item, nets, &board)?;
                    if board
                        .zones
                        .iter()
                        .any(|old| old.layer == zone.layer && old.net != zone.net)
                    {
                        return Err("different-net zones on one layer require priority support".into());
                    }
                    board.zones.push(zone);
                }
                _ => return Err(unsupported(item, "PCB")),
            }
            Ok(())
        })();
        refusals.note(pcb_file, || describe(item), result)?;
    }
    refusals.note(pcb_file, || "Edge.Cuts".into(), profile.place(&mut board))?;
    Ok((board, tracks, vias, stack_warnings))
}

fn scalar(item: &Expr, value: &str) -> bool {
    item.list().len() == 2 && item.arg(1) == value
}

fn single_unit_metadata(node: &Expr, symbol: &Symbol) -> bool {
    if node.list().len() != 2 {
        return false;
    }
    let unit = &node.list()[1];
    if unit.head() != "unit" || unit.list().len() != 3
        || !unit.child("name").is_some_and(|name| scalar(name, "A"))
    {
        return false;
    }
    unit.child("pins").is_some_and(|pins| {
        let numbers = &pins.list()[1..];
        numbers.len() == symbol.pins.len()
            && numbers.iter().map(Expr::atom).collect::<BTreeSet<_>>()
                == symbol.pins.iter().map(|pin| pin.number.as_str()).collect()
    })
}

fn side_pair(item: &Expr, value: &str) -> bool {
    item.list().len() == 3
        && ["front", "back"].iter().all(|side| item.child(side).is_some_and(|side| scalar(side, value)))
}

fn read_zone(item: &Expr, nets: &BTreeMap<String, String>, board: &Board) -> Result<Zone, String> {
    for setting in item.list().iter().skip(1) {
        match setting.head() {
            "net"
            | "net_name"
            | "layer"
            | "uuid"
            | "name"
            | "hatch"
            | "connect_pads"
            | "min_thickness"
            | "fill"
            | "polygon"
            | "filled_polygon"
            | "filled_areas_thickness" => {}
            "priority" if setting.arg(1) == "0" => {}
            _ => return Err(unsupported(setting, "zone")),
        }
    }
    let net = net_of(item, nets)?;
    if net.is_empty() || item.child("net_name").is_some_and(|e| e.arg(1) != net) {
        return Err("zone needs one consistent named net".into());
    }
    if item.list().iter().filter(|e| e.head() == "polygon").count() != 1 {
        return Err("zone needs one copper outline".into());
    }
    let outline = item
        .required("polygon")?
        .required("pts")?
        .list()
        .iter()
        .skip(1)
        .map(xy)
        .collect::<Result<_, _>>()?;
    let mut zone = Zone::new(
        &net,
        layer(field(item, "layer")?, board.layer_count)?,
        outline,
    );
    zone.min_width = um(item.required("min_thickness")?.number(1)?);
    let connect = item.required("connect_pads")?;
    let clearance = connect.required("clearance")?.number(1)?;
    if !board.rules.net_classes.is_empty()
        && !(0. ..=f64::from(board.rules.min_clearance()) / 1000.).contains(&clearance)
    {
        return Err(format!(
            "KiCad zone '{net}' has unsupported connect_pads clearance {clearance} mm"
        ));
    }
    if connect.list().len() != 2
        || (board.rules.net_classes.is_empty() && um(clearance) != board.rules.clearance)
    {
        return Err(format!(
            "zone {net} needs thermal connections and the board clearance"
        ));
    }
    let fill = item.required("fill")?;
    if fill.arg(1) != "yes" {
        return Err(format!(
            "zone {net} needs a supported solid fill and default island policy"
        ));
    }
    for setting in fill.list().iter().skip(2) {
        match setting.head() {
            "thermal_gap" | "thermal_bridge_width" => {}
            "island_removal_mode" if scalar(setting, "0") => {}
            _ => return Err(format!("zone {net}: {}", unsupported(setting, "fill"))),
        }
    }
    zone.thermal_gap = um(fill.required("thermal_gap")?.number(1)?);
    zone.spoke_width = um(fill.required("thermal_bridge_width")?.number(1)?);
    Ok(zone)
}

fn read_rules(
    settings: &Value,
    edition: u8,
    refusals: &mut Refusals,
    file: &str,
) -> Result<DesignRules, String> {
    let net_settings = &settings["net_settings"];
    let mut rules = DesignRules {
        net_class_of: refusals
            .note(file, || "net_settings assignments".into(), project_net_classes::read_assignments(net_settings))?
            .unwrap_or_default(),
        ..Default::default()
    };
    saved_defaults::check_project_rules(settings, edition, refusals, file)?;
    let classes = (|| -> Result<(), String> {
        if let Some(classes) = net_settings.get("classes") {
            let classes = classes.as_array().ok_or("invalid project net classes")?;
            let named = classes.iter().any(|class| class["name"] != "Default");
            let mut default_seen = false;
            let mut ordered = Vec::new();
            for class in classes {
                let name = class["name"]
                    .as_str()
                    .ok_or("KiCad net class needs a name")?;
                project_net_classes::check_class_fields(name, class)?;
                if name != "Default" {
                    ordered.push(project_net_classes::read_class(name, class)?);
                    continue;
                }
                if std::mem::replace(&mut default_seen, true) {
                    return Err("KiCad project has another Default net class".into());
                }
                if named {
                    let (_, default) = project_net_classes::read_class(name, class)?;
                    rules.clearance = default.clearance;
                    rules.track_width = default.track_width;
                    rules.via_diameter = default.via_diameter;
                    rules.via_drill = default.via_drill;
                    continue;
                }
                for (key, dest) in [
                    ("clearance", &mut rules.clearance),
                    ("track_width", &mut rules.track_width),
                    ("via_diameter", &mut rules.via_diameter),
                    ("via_drill", &mut rules.via_drill),
                ] {
                    if let Some(v) = class.get(key) {
                        *dest = um(v
                            .as_f64()
                            .filter(|n| (0. ..=1000.).contains(n))
                            .ok_or_else(|| format!("invalid class {key}"))?);
                    }
                }
            }
            if named && !default_seen {
                return Err("KiCad named net classes need an explicit Default class".into());
            }
            ordered.sort_by_key(|(priority, _)| *priority);
            rules.net_classes = ordered.into_iter().map(|(_, class)| class).collect();
            rules.check_net_classes()?;
        }
        Ok(())
    })();
    refusals.note(file, || "net_settings classes".into(), classes)?;
    if let Some(value) = settings.pointer("/board/design_settings/rules") {
        let fields = value.as_object().ok_or("invalid project board rules")?;
        for (key, value) in fields {
            let result = (|| -> Result<(), String> {
                if key == "min_clearance" && !rules.net_classes.is_empty() {
                    let floor = value
                        .as_f64()
                        .filter(|v| *v >= 0.)
                        .ok_or("invalid board rule min_clearance")?;
                    if floor > f64::from(rules.min_clearance()) / 1000. {
                        return Err(format!(
                            "KiCad board rule min_clearance ({floor} mm) overrides a net class clearance"
                        ));
                    }
                    return Ok(());
                }
                let dest = match key.as_str() {
                    "min_clearance" => &mut rules.clearance,
                    "min_copper_edge_clearance" => &mut rules.edge_clearance,
                    "min_hole_clearance" => &mut rules.hole_to_copper_clearance,
                    "min_hole_to_hole" => &mut rules.min_hole_spacing,
                    "min_via_annular_width" => &mut rules.min_annular_ring,
                    _ if saved_defaults::board_rule(edition, key, value) => return Ok(()),
                    _ => return Err(format!("unsupported KiCad board rule '{key}'")),
                };
                let previous = *dest;
                let value = um(value
                    .as_f64()
                    .filter(|n| (0. ..=1000.).contains(n))
                    .ok_or_else(|| format!("invalid board rule {key}"))?);
                *dest = if key == "min_clearance" {
                    previous.max(value)
                } else {
                    value
                };
                Ok(())
            })();
            refusals.note(file, || format!("board rules {key}"), result)?;
        }
    }
    Ok(rules)
}
