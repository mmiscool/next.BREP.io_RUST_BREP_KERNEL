//! A bounded subset of editable KiCad project import. The host provides the real
//! assembly occurrence for each imported part before the sheet can be bound.

use super::{Expr, FootprintFrame, parse, project_net_classes, resolve_in_frame};
use crate::board::{Board, CopperRef, DesignRules, Footprint, Placement, Track, Via, Zone};
use crate::hierarchy::repeated::SymbolSlot;
use crate::hierarchy::{ImportedNetName, Page};
use crate::{Document, DocumentKind, Label, PartSource, Point, Symbol, Terminal, Uuid, Wire};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};
use std::path::{Path, PathBuf};

mod board_constraints;
mod board_only;
pub(crate) mod custom_rules;
pub(crate) mod kept;
mod hierarchy_source;
mod fitting;
mod images;
pub mod models;
mod notes;
mod outline;
mod part_fields;
pub(in crate::kicad) mod footprint_texts;
pub(in crate::kicad) mod field_text;
mod saved_defaults;
mod stackup;
mod units;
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
/// would show. Empty `refusals` means the project's schematic and board
/// import: the check reads and binds as the import does. What only the app
/// does, staging each part and its 3D model, is not checked.
#[derive(Clone, Debug, Default, serde::Serialize)]
pub struct Check {
    pub refusals: Vec<Refusal>,
    pub warnings: Vec<String>,
    /// Every schematic note the import would create, page by page, even when
    /// refusals stop the project opening ([`note_placements`]).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<serde_json::Value>,
}

/// Each note of `document` with its page and where and how it is drawn, in
/// micrometres and whole degrees: a root note's page is `root`, a child
/// sheet's its name, a shared sheet's the names of its placements.
pub fn note_placements(document: &Document) -> Vec<serde_json::Value> {
    use crate::note::Note;
    use serde_json::json;
    let mut pages: Vec<(String, &[Note])> = vec![("root".into(), &document.notes)];
    if let Some(hierarchy) = &document.hierarchy {
        pages.push((hierarchy.child.name.clone(), &hierarchy.child.notes));
    }
    if let Some(repeated) = &document.repeated_hierarchy {
        for (file, instances) in repeated.files() {
            let names: Vec<&str> = instances.iter().map(|i| i.name.as_str()).collect();
            pages.push((format!("shared: {}", names.join(", ")), &file.notes));
        }
    }
    let mut out = vec![];
    for (page, notes) in pages {
        for note in notes {
            out.push(match note {
                Note::Text(t) => json!({
                    "page": page, "kind": "text", "text": t.text, "at": [t.at.x, t.at.y], "angle": t.angle,
                    "horizontal": t.horizontal, "vertical": t.vertical, "height": t.height, "width": t.width,
                    "bold": t.bold, "italic": t.italic,
                }),
                Note::Line(l) => json!({
                    "page": page, "kind": "line", "points": l.points.iter().map(|p| [p.x, p.y]).collect::<Vec<_>>(),
                    "width": l.width, "style": l.style,
                }),
                Note::Image(i) => json!({ "page": page, "kind": "image", "at": [i.at.x, i.at.y], "scale": i.scale }),
            });
        }
    }
    out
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

/// [`describe`] for an item of a page placed more than once: a symbol is
/// named by this placement's reference, from its instance annotation, and
/// not by the reference the shared file writes for its first placement.
fn describe_placed(item: &Expr, instance: Option<(&str, &str)>) -> String {
    let text = describe(item);
    if let Some((project, path)) = instance
        && item.head() == "symbol"
        && let Ok(written) = property(item, "Reference")
        && let Ok(record) = hierarchy_source::instance_record(item, project, path, written)
        && let Ok(reference) = field(record, "reference")
    {
        return text.replacen(&format!("symbol {written}"), &format!("symbol {reference}"), 1);
    }
    text
}

/// A KiCad power symbol on a page, as the importer places it.
struct PowerSymbol {
    reference: String,
    symbol: Symbol,
    page: Page,
    slot: Option<Uuid>,
    sheet_at: Point,
    sheet_rotation: u8,
    sheet_mirror: bool,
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
    sheet_mirror: bool,
    gates: Vec<crate::GatePlacement>,
    board_at: Point,
    board_rotation: u8,
    board_bottom: bool,
    board_reference: crate::board::field_text::FieldText,
    board_value: Option<crate::board::field_text::FieldText>,
    board_fields: Vec<crate::board::footprint_texts::PlacedField>,
    pad_nets: BTreeMap<String, String>,
    /// The bill of materials and fitting from the symbol, the position file
    /// from the footprint (`fitting::footprint`).
    pub fitting: crate::Fitting,
    footprint_attributes: fitting::FootprintAttributes,
    fields: BTreeMap<String, String>,
    locked: bool,
}

pub struct Project {
    pub parts: Vec<Part>,
    /// Power symbols: each names a net and is no part, so it reaches the sheet
    /// with no footprint and no assembly occurrence.
    power_symbols: Vec<PowerSymbol>,
    document: Document,
    track_nets: Vec<String>,
    via_nets: Vec<String>,
    /// KiCad no-connect markers, each on a pin of an imported symbol of its page.
    no_connects: Vec<(Page, Point)>,
    /// Things the import read but does not carry, each named for the user.
    pub warnings: Vec<String>,
    /// The KiCad major version whose rules read the board.
    edition: u8,
}

impl Project {
    /// The data of the files footprints keep inside the board file, sorted by
    /// checksum ([`crate::board::Board::embedded_files`]).
    pub fn embedded_files(&self) -> &[crate::board::EmbeddedFile] {
        &self.document.board.embedded_files
    }
    /// Bind the staged PCB to occurrences created by the host's Add component
    /// path. The returned document has passed both electrical and board checks.
    /// What only binding can find, such as copper that reaches no pad and
    /// keeps KiCad's net, is added to `warnings`.
    pub fn bind(
        self,
        insert: impl FnMut(&Part) -> Result<(String, PartSource), String>,
        warnings: &mut Vec<String>,
    ) -> Result<Document, String> {
        self.bind_listing(insert, &mut Vec::new(), warnings)
    }

    /// [`Self::bind`], listing in `problems` every net on which the
    /// schematic and the PCB disagree and every piece of copper that joins
    /// nets or loses its own (it returns the first). A problem in another
    /// step still ends the binding there.
    fn bind_listing(
        mut self,
        mut insert: impl FnMut(&Part) -> Result<(String, PartSource), String>,
        problems: &mut Vec<String>,
        warnings: &mut Vec<String>,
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
            set_mirror(&mut self.document, id, part.sheet_mirror);
            if !part.gates.is_empty() {
                let component = self.document.components.iter_mut().find(|c| c.id == id).unwrap();
                component.gates = part.gates;
                self.document.refresh_version();
            }
            set_fitting(&mut self.document, id, part.fitting);
            if let Some(component) = self.document.components.iter_mut().find(|c| c.id == id) {
                component.fields = part.fields;
            }
            put_on_page(&mut self.document, id, part.page, part.slot);
            self.document.set_value(&[id], &part.value);
            self.document.board.placements.push(Placement {
                component: id,
                footprint: part.footprint,
                at: part.board_at,
                rotation: part.board_rotation,
                bottom: part.board_bottom,
                reference_text: Some(part.board_reference),
                value_text: part.board_value,
                fields: part.board_fields,
            });
            if part.locked {
                self.document.board.kept.locked_parts.insert(id);
            }
            for (pin, net) in part.pad_nets {
                expected.insert((id, pin), net);
            }
        }
        // The parts' footprints may need a newer version (paste openings).
        self.document.refresh_version();
        // A sheet drawn from the board names each connected pin's net with a
        // label of the board's net, so its nets are the board's.
        if self.document.generated_sheet {
            for ((component, pin), net) in &expected {
                if !net.is_empty() {
                    self.document.set_net_flag(Terminal { component: *component, pin: pin.clone() }, net)?;
                }
            }
        }
        let mut flagged_slots = BTreeSet::new();
        for power in self.power_symbols {
            let id = self.document.place_power_symbol(power.symbol, power.sheet_at, power.sheet_rotation)?;
            set_mirror(&mut self.document, id, power.sheet_mirror);
            self.document.set_reference(id, &power.reference)?;
            put_on_page(&mut self.document, id, power.page, power.slot);
            // The symbol's net flag names a net of the whole design, as a KiCad
            // power symbol's net does: it goes on the symbol's own page as a
            // global label, which the attach below binds to its pin.
            let mut flags = vec![];
            self.document.labels.retain(|label| {
                let mine = label.terminal.as_ref().is_some_and(|t| t.component == id);
                if mine {
                    flags.push(label.clone());
                }
                !mine
            });
            for mut flag in flags {
                flag.terminal = None;
                let id = flag.id;
                match power.page {
                    Page::Root => {
                        self.document.labels.push(flag);
                        if let Some(hierarchy) = &mut self.document.hierarchy {
                            hierarchy.root_global_labels.insert(id);
                        } else if let Some(hierarchy) = &mut self.document.repeated_hierarchy {
                            hierarchy.root_global_labels.insert(id);
                        }
                    }
                    Page::Child => {
                        let child = &mut self.document.hierarchy.as_mut().unwrap().child;
                        child.labels.push(flag);
                        child.global_labels.insert(id);
                    }
                    Page::Instance(instance) => {
                        // The instances of one file share its drawing: one flag per slot.
                        if !flagged_slots.insert(power.slot) {
                            continue;
                        }
                        let (child, _) = self
                            .document
                            .repeated_hierarchy
                            .as_mut()
                            .and_then(|hierarchy| hierarchy.file_of_mut(instance))
                            .expect("an imported child sheet instance");
                        child.labels.push(flag);
                        child.global_labels.insert(id);
                    }
                }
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
        let mut marked_pages = vec![];
        for (page, _) in &self.no_connects {
            if !marked_pages.contains(page) {
                marked_pages.push(*page);
            }
        }
        for page in marked_pages {
            let points: Vec<Point> = self
                .no_connects
                .iter()
                .filter(|(on, _)| *on == page)
                .map(|(_, at)| *at)
                .collect();
            match self.document.schematic_page(page) {
                Some(mut drawing) => {
                    mark_no_connects(&mut drawing, &points);
                    self.document.apply_schematic_page(page, drawing, None)?;
                }
                None => mark_no_connects(&mut self.document, &points),
            }
        }
        self.document.validate()?;
        let mut declared = BTreeSet::new();
        let mut schematic = self.document.netlist();
        // A power symbol's pin names its net and has no board pad.
        let power: BTreeSet<Uuid> = self
            .document
            .components
            .iter()
            .filter(|c| c.symbol.power_net.is_some())
            .map(|c| c.id)
            .collect();
        for net in &mut schematic.nets {
            net.pins.retain(|pin| !power.contains(&pin.component_id));
        }
        // Every net that disagrees is listed, not only the first.
        'nets: for net in &schematic.nets {
            if net.pins.is_empty() {
                continue;
            }
            let first = &net.pins[0];
            let expected_name = expected
                .get(&(first.component_id, first.number.clone()));
            let Some(expected_name) = expected_name else {
                problems.push(format!(
                    "{} pin {} has no numbered board pad",
                    first.reference, first.number
                ));
                continue;
            };
            for pin in &net.pins {
                if expected.get(&(pin.component_id, pin.number.clone())) != Some(expected_name) {
                    problems.push(format!(
                        "schematic and PCB disagree on the net of {} pin {}",
                        pin.reference, pin.number
                    ));
                    continue 'nets;
                }
            }
            if expected_name.is_empty() {
                if net.pins.len() != 1 {
                    problems.push(format!(
                        "PCB has no net for the connected schematic pins at {}.{}",
                        first.reference, first.number
                    ));
                }
                continue;
            }
            if !declared.insert(expected_name.clone()) {
                problems.push(format!(
                    "PCB net '{expected_name}' joins separate schematic nets"
                ));
                continue;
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
                        problems.push(format!(
                            "schematic net '{}' disagrees with PCB net '{expected_name}' at {} pin {}",
                            net.name, first.reference, first.number
                        ));
                        continue;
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
                problems.push(format!(
                    "schematic labels {:?} disagree with PCB net '{expected_name}'",
                    net.labels
                ));
                continue;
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
        if let Some(first) = problems.first() {
            return Err(first.clone());
        }
        self.document.validate()?;
        let netlist = self.document.netlist();
        // Whether each assigned net has a schematic label to carry its class
        // is the export's question: an assignment on a net that only
        // hierarchical ports join imports and is used.
        if !self.document.board.rules.net_class_of.is_empty() {
            project_net_classes::check_classes(&self.document.board.rules)?;
        }
        if let Some(warning) = keep_floating_nets(&mut self.document.board, &netlist, &self.track_nets, &self.via_nets) {
            warnings.push(warning);
            self.document.refresh_version();
        }
        check_copper(&self.document.board, &netlist, &self.track_nets, &self.via_nets, problems)?;
        let reports = self.document.board.try_fill_zones(&netlist)?;
        let empty: Vec<String> = reports
            .iter()
            .filter_map(|report| {
                let why = report.empty_because.as_ref()?;
                let zone = self.document.board.zones.iter().find(|zone| zone.id == report.zone)?;
                Some(format!("{} ({why})", crate::board::zones::describe(zone, self.document.board.layer_count)))
            })
            .collect();
        if !empty.is_empty() {
            warnings.push(format!("{} KiCad zones fill empty in BREP's refill: {}", empty.len(), empty.join("; ")));
        }
        if let Some(warning) = kicad_nine_slots(self.edition, &self.document) {
            warnings.push(warning);
        }
        check_copper(&self.document.board, &netlist, &self.track_nets, &self.via_nets, problems)?;
        Ok(self.document)
    }
}

/// KiCad 9 pours keep only the hole clearance from an unplated slot, though
/// both editions' checks hold copper the edge clearance from one; BREP's refill
/// keeps the edge clearance, as KiCad 10 fills. Named for a KiCad 9 board with
/// a pour.
fn kicad_nine_slots(edition: u8, document: &Document) -> Option<String> {
    let board = &document.board;
    if edition != 9 || board.zones.is_empty() || board.rules.edge_clearance <= board.rules.hole_to_copper_clearance {
        return None;
    }
    let references: BTreeMap<_, _> = document.components.iter().map(|c| (c.id, c.reference.as_str())).collect();
    let slots: Vec<String> = board
        .placements
        .iter()
        .flat_map(|placement| placement.footprint.pads.iter().map(move |pad| (placement, pad)))
        .filter(|(_, pad)| pad.is_unplated_slot())
        .map(|(placement, pad)| {
            let reference = references.get(&placement.component).copied().unwrap_or("?");
            if pad.number.is_empty() { format!("{reference} unnumbered pad") } else { format!("{reference} pad {}", pad.number) }
        })
        .collect();
    (!slots.is_empty()).then(|| {
        format!(
            "KiCad 9 fills a pour only the hole clearance from an unplated slot; BREP refills it {:.3} mm (the board edge clearance) back, as KiCad 10 fills it and as both editions' checks hold copper to it: {}",
            f64::from(board.rules.edge_clearance) / 1000.,
            slots.join(", ")
        )
    })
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

/// Copper that reaches no pad through tracks and vias has no net from the
/// schematic, and the refill, which joins copper by its nets, would clear
/// around it. KiCad keeps the net its file gives such a piece, dangling or
/// joined by a pour, so each such track and via keeps it here too
/// ([`crate::board::Track::net`]). A via that a pour of its own net stitches
/// ([`Board::stitched_nets`]) and whose saved fill already joins it to that
/// net needs nothing, as before. Returns the warning naming every piece kept,
/// if there is one.
fn keep_floating_nets(board: &mut Board, netlist: &crate::Netlist, tracks: &[String], vias: &[String]) -> Option<String> {
    let connectivity = board.connectivity_of(netlist, false);
    let stitched = board.stitched_nets(&connectivity);
    let saved = board.connectivity(netlist);
    let mut kept = Vec::new();
    let mut seen = BTreeSet::new();
    for (i, item) in connectivity.items.iter().enumerate() {
        let island = connectivity.islands[i];
        if !connectivity.island_nets[island].is_empty() {
            continue;
        }
        // A pad's own grid of vias is not in the file's vias.
        let Some(net) = (match item.owner {
            CopperRef::Track { track, .. } => tracks.get(track),
            CopperRef::Via(via) => vias.get(via),
            CopperRef::Pad { .. } | CopperRef::Drawing { .. } => None,
        }) else {
            continue;
        };
        if net.is_empty()
            || (stitched.get(&island) == Some(net) && saved.island_net(saved.islands[i]) == Some(net.as_str()))
        {
            continue;
        }
        // A track is one item per segment: name it once.
        let piece = match item.owner {
            CopperRef::Track { track, .. } => (0, track),
            CopperRef::Via(via) => (1, via),
            CopperRef::Pad { .. } | CopperRef::Drawing { .. } => continue,
        };
        if seen.insert(piece) {
            kept.push((item.owner, net.clone()));
        }
    }
    if kept.is_empty() {
        return None;
    }
    let named: Vec<String> = kept
        .iter()
        .map(|(owner, net)| match *owner {
            CopperRef::Track { track, .. } => {
                let track = &board.tracks[track];
                let (a, b) = (track.points[0], track.points[track.points.len() - 1]);
                format!(
                    "'{net}' track on {} from {} to {}",
                    crate::board::layer_name(track.layer, board.layer_count),
                    millimetres(a),
                    millimetres(b)
                )
            }
            CopperRef::Via(via) => format!("'{net}' via at {}", millimetres(board.vias[via].at)),
            CopperRef::Pad { .. } | CopperRef::Drawing { .. } => unreachable!(),
        })
        .collect();
    for (owner, net) in kept {
        match owner {
            CopperRef::Track { track, .. } => board.tracks[track].net = Some(net),
            CopperRef::Via(via) => board.vias[via].net = Some(net),
            CopperRef::Pad { .. } | CopperRef::Drawing { .. } => {}
        }
    }
    Some(format!(
        "{} pieces of PCB copper reach no pad through tracks or vias (a pour may still join them); KiCad keeps them on the net its file gives them, and so does BREP: {}",
        named.len(),
        named.join("; ")
    ))
}

/// A point in millimetres, as KiCad writes it: `(18.5, 20)`.
fn millimetres(p: crate::Point) -> String {
    format!("({}, {})", f64::from(p.x) / 1000.0, f64::from(p.y) / 1000.0)
}

/// Every piece of copper joining two nets, or whose net is not the one the
/// PCB gives it, pushed to `problems`; the first is returned.
fn check_copper(
    board: &Board,
    netlist: &crate::Netlist,
    tracks: &[String],
    vias: &[String],
    problems: &mut Vec<String>,
) -> Result<(), String> {
    let connectivity = board.connectivity(netlist);
    let start = problems.len();
    let mut joined = BTreeSet::new();
    for (i, item) in connectivity.items.iter().enumerate() {
        let island = connectivity.islands[i];
        if connectivity.island_nets[island].len() > 1 {
            if joined.insert(island) {
                problems.push(format!(
                    "board copper joins different schematic nets {:?} near {:?}",
                    connectivity.island_nets[island],
                    item.shape.center()
                ));
            }
            continue;
        }
        let expected = match item.owner {
            CopperRef::Track { track, .. } => Some(&tracks[track]),
            CopperRef::Via(via) => vias.get(via),
            CopperRef::Pad { .. } | CopperRef::Drawing { .. } => None,
        };
        if let Some(net) = expected
            && connectivity.island_net(island).unwrap_or("") != net
        {
            problems.push(format!(
                "board copper near {:?} cannot retain its declared net '{net}': it joins copper of '{}'",
                item.shape.center(),
                connectivity.island_net(island).unwrap_or("")
            ));
        }
    }
    match problems.get(start) {
        Some(first) => Err(first.clone()),
        None => Ok(()),
    }
}

/// A footprint's schematic instance path, when it has one.
fn schematic_path(footprint: &Expr) -> Option<&str> {
    footprint
        .child("path")
        .map(|path| path.arg(1))
        .filter(|path| !path.is_empty())
}

/// A footprint ID with ':', '.' and '-' flattened to '_', as some boards store
/// it ('Lib_SOT_23_3' for 'Lib:SOT-23-3').
fn flattened(id: &str) -> String {
    id.replace([':', '.', '-'], "_")
}

/// Every footprint ID the schematic's symbols name, by its flattened form.
fn symbol_footprint_ids<'a>(sources: impl IntoIterator<Item = &'a Expr>) -> BTreeMap<String, BTreeSet<String>> {
    let mut ids: BTreeMap<String, BTreeSet<String>> = BTreeMap::new();
    for source in sources {
        for item in source.list().iter().filter(|item| item.head() == "symbol") {
            if let Ok(id) = property(item, "Footprint")
                && !id.is_empty()
            {
                ids.entry(flattened(id)).or_default().insert(id.to_owned());
            }
        }
    }
    ids
}

/// A footprint with no schematic path is linked by reference only when it is
/// the footprint and value the schematic symbol names. True when the board
/// names the footprint only in the flattened form ([`flattened`]), which must
/// stand for one footprint ID of the schematic's (`symbol_ids`), never two.
fn link_by_reference(
    name: &str,
    symbol: &Expr,
    footprint: &Expr,
    symbol_ids: &BTreeMap<String, BTreeSet<String>>,
) -> Result<bool, String> {
    let wanted = property(symbol, "Footprint").unwrap_or("");
    let exact = wanted == footprint.arg(1);
    if !exact
        && let Some(ids) = symbol_ids.get(&flattened(wanted)).filter(|ids| ids.len() > 1)
    {
        let ids: Vec<_> = ids.iter().map(|id| format!("'{id}'")).collect();
        return Err(format!(
            "{name}: PCB footprint '{}' has no schematic path and its flattened ID stands for more than one schematic footprint ({})",
            footprint.arg(1),
            ids.join(", ")
        ));
    }
    if !exact && flattened(wanted) != flattened(footprint.arg(1)) {
        return Err(format!(
            "{name}: PCB footprint '{}' has no schematic path and is not the footprint '{wanted}' its schematic symbol names",
            footprint.arg(1)
        ));
    }
    let (value, placed) = (property(symbol, "Value").unwrap_or(""), property(footprint, "Value").unwrap_or(""));
    if value != placed {
        return Err(format!(
            "{name}: PCB footprint value '{placed}' has no schematic path and differs from its schematic symbol's value '{value}'"
        ));
    }
    Ok(!exact)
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
fn board_edition(pcb: &Expr) -> Result<Option<u8>, String> {
    Ok(match field(pcb, "version")? {
        "20241229" => Some(9),
        "20260206" => Some(10),
        _ => None,
    })
}

/// The KiCad edition of the project, from both files, or from the board
/// alone when it opens without its schematic.
fn revision(schematic: Option<&Expr>, pcb: &Expr) -> Result<u8, String> {
    let board = field(pcb, "version")?;
    let Some(schematic) = schematic else {
        return board_edition(pcb)?.ok_or_else(|| {
            format!("unsupported KiCad PCB revision {board}; choose a qualified KiCad 9 or 10 board")
        });
    };
    let sch = field(schematic, "version")?;
    match (schematic_edition(sch), board_edition(pcb)?) {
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
    read_with_rules_and_children(title, settings, schematic, pcb, None, read_child)
}

/// Read a project with its optional, same-stem custom design rules.
pub fn read_with_rules_and_children(
    title: &str,
    settings: &str,
    schematic: &str,
    pcb: &str,
    rules: Option<&str>,
    read_child: impl FnMut(&str) -> Result<ChildSchematic, String>,
) -> Result<Project, String> {
    read_project(title, settings, Some(schematic), pcb, rules, read_child, &mut Refusals::default())
}

/// Read a KiCad board opened without its schematic: each footprint becomes a
/// part with a box symbol BREP draws (one pin per numbered pad) and every
/// connected pin a net label with the board's net, so the design's nets are
/// the board's; nothing is compared, there being no schematic. With no
/// project file (`settings` `None`), KiCad's own defaults apply, named in a
/// warning.
pub fn read_board_only(title: &str, settings: Option<&str>, pcb: &str, rules: Option<&str>) -> Result<Project, String> {
    let mut project = read_project(
        title,
        settings.unwrap_or(board_only::DEFAULT_SETTINGS),
        None,
        pcb,
        rules,
        |name| Err(format!("Child schematic '{name}' has no schematic to belong to")),
        &mut Refusals::default(),
    )?;
    project.warnings.extend(settings.is_none().then(|| board_only::NO_SETTINGS.to_owned()));
    Ok(project)
}

/// Every refusal [`read_board_only`] would meet, in one pass.
pub fn check_board_only(title: &str, settings: Option<&str>, pcb: &str, rules: Option<&str>) -> Check {
    let mut check = check_project(
        title,
        settings.unwrap_or(board_only::DEFAULT_SETTINGS),
        None,
        pcb,
        rules,
        |name| Err(format!("Child schematic '{name}' has no schematic to belong to")),
    );
    check.warnings.extend(settings.is_none().then(|| board_only::NO_SETTINGS.to_owned()));
    check
}

/// Read the project as [`read_with_children`] does, but list every refusal
/// (file, item, reason) instead of stopping at the first, then run the
/// import's binding ([`Project::bind`]) on what was read, listing every net
/// the schematic and PCB disagree on; another binding problem ends the list.
/// A refusal the reader cannot read past (a file that does not parse) ends
/// the list.
pub fn check_with_children(
    title: &str,
    settings: &str,
    schematic: &str,
    pcb: &str,
    read_child: impl FnMut(&str) -> Result<ChildSchematic, String>,
) -> Check {
    check_with_rules_and_children(title, settings, schematic, pcb, None, read_child)
}

/// Check the same project and optional custom rules as the importer.
pub fn check_with_rules_and_children(
    title: &str,
    settings: &str,
    schematic: &str,
    pcb: &str,
    rules: Option<&str>,
    read_child: impl FnMut(&str) -> Result<ChildSchematic, String>,
) -> Check {
    check_project(title, settings, Some(schematic), pcb, rules, read_child)
}

fn check_project(
    title: &str,
    settings: &str,
    schematic: Option<&str>,
    pcb: &str,
    rules: Option<&str>,
    read_child: impl FnMut(&str) -> Result<ChildSchematic, String>,
) -> Check {
    let mut refusals = Refusals {
        collect: true,
        list: Vec::new(),
    };
    let result = read_project(title, settings, schematic, pcb, rules, read_child, &mut refusals);
    let mut check = Check {
        refusals: refusals.list,
        warnings: Vec::new(),
        notes: Vec::new(),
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
            check.notes = note_placements(&project.document);
            // The binding the import does runs here too, even past the
            // reader's refusals, so they cannot hide what it would refuse.
            // A part the reader refused is not staged, so a binding refusal
            // that follows one may come from it, and says so.
            let after = if check.refusals.is_empty() {
                "assembly"
            } else {
                "assembly (after the refusals above, which it may follow from)"
            };
            let mut number = 0;
            let mut problems = Vec::new();
            let bound = project.bind_listing(
                |part| {
                    number += 1;
                    Ok((
                        format!("CHECK{number}"),
                        PartSource {
                            key: part.reference.clone(),
                            signature: "check".into(),
                            instance: None,
                        },
                    ))
                },
                &mut problems,
                &mut check.warnings,
            );
            if let Err(reason) = bound {
                if problems.is_empty() {
                    problems.push(reason);
                }
                check.refusals.extend(problems.into_iter().map(|reason| refusal(after, reason)));
            }
        }
    }
    check
}

fn read_project(
    title: &str,
    settings: &str,
    schematic: Option<&str>,
    pcb: &str,
    rules: Option<&str>,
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
    let pcb_text = pcb;
    let schematic = schematic.map(parse).transpose().map_err(|e| format!(".kicad_sch: {e}"))?;
    let pcb = parse(pcb).map_err(|e| format!(".kicad_pcb: {e}"))?;
    if schematic.as_ref().is_some_and(|schematic| schematic.head() != "kicad_sch") || pcb.head() != "kicad_pcb" {
        return Err("expected one .kicad_sch and one .kicad_pcb".into());
    }
    // A check reads an unknown board revision with the newest rules.
    let version = refusals
        .note(&pcb_file, || "version".into(), revision(schematic.as_ref(), &pcb))?
        .unwrap_or(if field(&pcb, "version")? == "20241229" { 9 } else { 10 });
    let mut document = Document::new(DocumentKind::Schematic);
    document.title = title.to_owned();
    document.generated_sheet = schematic.is_none();
    let hierarchy = match &schematic {
        Some(schematic) => hierarchy_source::read(schematic, title, read_child),
        None => Ok(None),
    };
    // Parts on child sheets that cannot be read have no schematic occurrence;
    // the check names the sheets once instead of every footprint on them.
    let children_refused = hierarchy.is_err()
        && schematic.as_ref().is_some_and(|schematic| schematic.list().iter().any(|item| item.head() == "sheet"));
    let hierarchy = refusals.note(&sch_file, || "hierarchy".into(), hierarchy)?.flatten();
    let mut sheet_warnings = Vec::new();
    let child_sources = hierarchy.map_or_else(Vec::new, |source| {
        sheet_warnings = source.warnings;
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
    let root_path = match &schematic {
        Some(schematic) => format!("/{}", field(schematic, "uuid")?),
        None => String::new(),
    };
    let nets = refusals
        .note(&pcb_file, || "net table".into(), board_nets(&pcb, version))?
        .unwrap_or_default();
    let (mut board, track_nets, via_nets, stack_warnings) =
        read_board(&pcb, pcb_text, &nets, &settings, version, refusals, [&pro_file, &pcb_file])?;
    if let Some(text) = rules {
        custom_rules::read(text, &mut board, &format!("{title}.kicad_dru"), refusals)?;
    }
    let mut warnings: Vec<String> = saved_defaults::other_edition_defaults(&settings, version)
        .into_iter()
        .chain(custom_rules::warning(&board))
        .chain(copper_layer_names(&pcb))
        .chain(stack_warnings)
        .chain(sheet_warnings)
        .collect();
    let mut footprints = BTreeMap::new();
    let mut footprints_by_path = BTreeMap::new();
    // Footprints that carry no schematic path. Each is linked to the one
    // schematic symbol with its annotated reference, as KiCad's Update PCB
    // re-links by reference, or refused by name.
    let mut unpathed = BTreeSet::new();
    let mut linked_by_reference = BTreeSet::new();
    // Footprints linked by reference whose board ID is the symbol's with ':'
    // and '.' flattened to '_', each named in a warning.
    let mut flattened_ids = BTreeSet::new();
    let symbol_ids = symbol_footprint_ids(schematic.iter().chain(&child_sources));
    for node in pcb.list().iter().filter(|e| e.head() == "footprint") {
        let Some(reference) = refusals.note(&pcb_file, || describe(node), property(node, "Reference"))? else {
            continue;
        };
        if footprints.insert(reference, node).is_some() {
            refusals.note(&pcb_file, || describe(node), Err::<(), _>(format!("PCB footprint {reference} appears twice")))?;
            continue;
        }
        let Some(path) = schematic_path(node) else {
            unpathed.insert(reference);
            continue;
        };
        if repeated {
            let relative = path
                .strip_prefix(&root_path)
                .filter(|path| path.starts_with('/'))
                .unwrap_or(path);
            if let Some(other) = footprints_by_path.insert(relative, reference) {
                refusals.note(&pcb_file, || describe(node), Err::<(), _>(format!(
                    "PCB footprints {other} and {reference} share instance path '{path}'"
                )))?;
            }
        }
    }
    let children: Vec<_> = document
        .schematic_children()
        .map(|child| (child.page, child.id, child.name.to_owned()))
        .collect();
    drawn_pages.extend(children.first().map(|(page, _, _)| *page));
    // A board opened alone has no page to read: its parts come from its
    // footprints below.
    let pages = schematic.iter().flat_map(|_| {
        std::iter::once((Page::Root, None, None)).chain(
            children
                .iter()
                .cloned()
                .map(|(page, id, name)| (page, Some(id), Some(name))),
        )
    });
    let mut parts = Vec::new();
    let mut power_symbols = Vec::new();
    // Symbols the import leaves out, each named in a warning: '#' symbols that
    // name no net (PWR_FLAG), and symbols KiCad keeps off the board.
    let mut virtual_symbols = BTreeSet::new();
    let mut off_board_symbols = BTreeSet::new();
    let mut no_connects = Vec::new();
    let mut note_warnings = notes::NoteWarnings::default();
    let mut fitting_warnings = fitting::FittingWarnings::default();
    let mut field_warnings = part_fields::FieldWarnings::default();
    let mut model_warnings = models::ModelWarnings::default();
    let mut edit_times = 0usize;
    let mut pad_warnings = PadWarnings::default();
    let mut worksheets = BTreeSet::new();
    // No-connect markers on hierarchical sheet pins: KiCad's way of leaving a
    // sheet's port open on purpose, which BREP has no marker for.
    let mut open_sheet_pins = BTreeSet::new();
    for (page, id, child_name) in pages {
        let relative_path = id.map_or_else(String::new, |id| format!("/{id}"));
        let full_path = format!("{root_path}{relative_path}");
        let page_source = if page == Page::Root {
            schematic.as_ref().expect("a page is read only with its schematic")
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
        // No-connect markers are matched to pins once the whole page is read:
        // KiCad writes them before the symbols.
        let mut page_no_connects = Vec::new();
        let mut page_pins = BTreeSet::new();
        let mut skipped_pins = BTreeSet::new();
        // The pins of every symbol the page places, imported or refused: a
        // no-connect marker on a refused symbol's pin goes with that symbol's
        // refusal, which names the cause once.
        let mut attempted_pins = BTreeSet::new();
        // Each sheet pin the page draws, by its point: the sheet and pin names.
        let mut sheet_pins = BTreeMap::new();
        let mut page_notes = Vec::new();
        let Some(lib) = refusals.note(&page_file, || "lib_symbols".into(), page_source.required("lib_symbols"))? else {
            continue;
        };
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
        let instance = repeated.then_some((title, full_path.as_str()));
        let mut placed_units: BTreeMap<_, Vec<_>> = BTreeMap::new();
        for item in page_source.list().iter().filter(|item| item.head() == "symbol") {
            if let Ok(unit) = units::placed(item, instance) {
                placed_units.entry(unit.reference).or_default().push(unit);
            }
        }
        let mut grouped = BTreeSet::new();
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
                    "no_connect" if draw_page => {
                        page_no_connects.push((xy(item.required("at")?)?, item));
                    }
                    // The files a sheet keeps inside it. A drawing-sheet
                    // template (`worksheet`) is the title block's frame, not
                    // geometry: skipped and named. Any other file is refused.
                    "embedded_files" => {
                        let files: Vec<_> = item.list().iter().filter(|e| e.head() == "file").collect();
                        if let Some(other) = files.iter().find(|file| file.child("type").map_or("", |t| t.arg(1)) != "worksheet") {
                            let name = other.child("name").map_or("", |n| n.arg(1));
                            return Err(format!("unsupported embedded file '{name}' in a schematic (only a drawing-sheet template is skipped)"));
                        }
                        for file in files {
                            worksheets.insert(format!("{page_file} '{}'", file.child("name").map_or("", |n| n.arg(1))));
                        }
                    }
                    "text" if draw_page => page_notes.extend(notes::text(item, &mut note_warnings)?),
                    "rectangle" if draw_page => page_notes.push(notes::rectangle(item, &mut note_warnings)?),
                    "polyline" if draw_page => page_notes.push(notes::polyline(item, &mut note_warnings)?),
                    "image" if draw_page => page_notes.push(images::read(item)?),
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
                    "wire" | "junction" | "no_connect" | "text" | "polyline" | "rectangle" | "image" => {}
                    "hierarchical_label" if project_net_classes::label_class(item)?.is_some() => {
                        return Err(format!(
                            "KiCad hierarchical label '{}' has an unsupported net class field",
                            item.arg(1)
                        ));
                    }
                    "symbol" => {
                        let placed = units::placed(item, instance)?;
                        let name = placed.reference;
                        let definition = units::definition(item)?;
                        let mut symbol = resolve_in_frame(definition, "", &defs, &mut BTreeSet::new(), false)
                            .map_err(|e| format!("{name}: {e}"))?;
                        symbol.library_id = units::library_id(item)?;
                        if let Ok(at) = item.required("at")
                            && let (Ok(p), Ok(turns)) = (xy(at), rotation(at))
                            && let Ok((mirror, turns)) = mirror_pose(item, turns)
                        {
                            attempted_pins.extend(units::placed_pins(&symbol, placed.number, p, turns, mirror));
                        }
                        let mut take_slot = |id: &str, at: Point, rotation: u8, mirror: bool, fitting: crate::Fitting| -> Result<Option<Uuid>, String> {
                            if !matches!(page, Page::Instance(_)) {
                                return Ok(None);
                            }
                            let slot = id.parse().map_err(|_| {
                                format!("{name}: invalid KiCad template symbol UUID '{id}'")
                            })?;
                            if slots.insert(slot, SymbolSlot { at, rotation, mirror, fitting: fitting.shared() }).is_some() {
                                return Err(format!(
                                    "{name}: duplicate KiCad template symbol UUID '{id}'"
                                ));
                            }
                            Ok(Some(slot))
                        };
                        if symbol.power_net.is_some() || name.starts_with('#') {
                            if symbol.power_net.is_none() {
                                virtual_symbols.insert(name.to_owned());
                                let at = item.required("at")?;
                                let (mirror, turns) = mirror_pose(item, rotation(at)?)?;
                                skipped_pins.extend(pin_points(&symbol, xy(at)?, turns, mirror));
                                return Ok(());
                            }
                            // KiCad 10 writes (power global) or (power local); a
                            // local one names a net of its own sheet only.
                            if defs
                                .get(definition)
                                .and_then(|def| def.child("power"))
                                .is_some_and(|power| power.arg(1) == "local")
                            {
                                return Err(format!(
                                    "{name}: a KiCad local power symbol (a net of its own sheet only) is not supported yet"
                                ));
                            }
                            // KiCad names the net by the placed symbol's value.
                            symbol.power_net = Some(property(item, "Value")?.to_owned());
                            if symbol.gate_count() > 0 || placed.number != 1 {
                                return Err(format!(
                                    "{name}: this slice needs a single-unit power symbol"
                                ));
                            }
                            let at = item.required("at")?;
                            let sheet_at = xy(at)?;
                            let (sheet_mirror, sheet_rotation) = mirror_pose(item, rotation(at)?)?;
                            page_pins.extend(pin_points(&symbol, sheet_at, sheet_rotation, sheet_mirror));
                            power_symbols.push(PowerSymbol {
                                reference: name.to_owned(),
                                symbol,
                                page,
                                slot: take_slot(field(item, "uuid")?, sheet_at, sheet_rotation, sheet_mirror, crate::Fitting::default())?,
                                sheet_at,
                                sheet_rotation,
                                sheet_mirror,
                            });
                            return Ok(());
                        }
                        if item.child("on_board").is_some_and(|v| v.arg(1) == "no") {
                            off_board_symbols.insert(name.to_owned());
                            let at = item.required("at")?;
                            let (mirror, turns) = mirror_pose(item, rotation(at)?)?;
                            skipped_pins.extend(units::placed_pins(&symbol, placed.number, xy(at)?, turns, mirror));
                            return Ok(());
                        }
                        let group = if symbol.gate_count() > 1 {
                            if !grouped.insert(name) {
                                return Ok(());
                            }
                            Some(units::group(name, &symbol, &placed_units[name])?)
                        } else {
                            if placed.number != 1 {
                                return Err(format!("{name}: unit {} has no symbol definition", placed.number));
                            }
                            None
                        };
                        let item = group.as_ref().map_or(item, |group| group.primary);
                        let id = field(item, "uuid")?;
                        let unit_ids = group.as_ref().map_or_else(|| std::slice::from_ref(&id), |group| group.ids.as_slice());
                        if repeated {
                            let mut linked = false;
                            for unit_id in unit_ids {
                                let key = format!("{relative_path}/{unit_id}");
                                if let Some(found) = footprints_by_path.remove(key.as_str()) {
                                    if found != name {
                                        return Err(format!(
                                            "{name}: PCB footprint {found} has this schematic instance path '{full_path}/{unit_id}'"
                                        ));
                                    }
                                    linked = true;
                                }
                            }
                            if !linked && !unpathed.contains(name) {
                                return Err(format!(
                                    "{name}: no PCB footprint for schematic instance '{full_path}/{id}'"
                                ));
                            }
                        }
                        let footprint = footprints.remove(name).ok_or_else(|| {
                            if linked_by_reference.contains(name) {
                                format!("{name}: two schematic symbols carry this reference; a PCB footprint with no schematic path links to exactly one")
                            } else {
                                format!("{name}: schematic part has no placed PCB footprint")
                            }
                        })?;
                        let symbol_fitting = fitting::symbol(item, name)?;
                        if let Some(path) = schematic_path(footprint) {
                            if !unit_ids.iter().any(|unit_id| {
                                path == format!("{full_path}/{unit_id}")
                                    || path == format!("{relative_path}/{unit_id}")
                            }) {
                                return Err(format!(
                                    "{name}: PCB footprint path {path} does not match schematic symbol {id}"
                                ));
                            }
                        } else {
                            linked_by_reference.insert(name.to_owned());
                            if link_by_reference(name, item, footprint, &symbol_ids)? {
                                flattened_ids.insert(name.to_owned());
                            }
                        }
                        let sheet_at = item.required("at")?;
                        let (value, sheet_at) = (property(item, "Value")?, (xy(sheet_at)?, rotation(sheet_at)?));
                        let mut part = read_part(
                            value, sheet_at, footprint, name, symbol, &nets, board.layer_count, &mut model_warnings, &mut pad_warnings,
                        )?;
                        if footprint.child("tedit").is_some() {
                            edit_times += 1;
                        }
                        part.page = page;
                        (part.sheet_mirror, part.sheet_rotation) = mirror_pose(item, part.sheet_rotation)?;
                        part.fitting = fitting_warnings.settle(name, Some(symbol_fitting), &part.footprint_attributes);
                        part.fields = field_warnings.read(
                            name, placed_units[name].iter().map(|unit| unit.item), &part.symbol, &part.board_fields,
                        );
                        part.slot = take_slot(id, part.sheet_at, part.sheet_rotation, part.sheet_mirror, part.fitting)?;
                        if let Some(group) = group {
                            for gate in &group.gates {
                                page_pins.extend(units::placed_pins(
                                    &part.symbol, gate.gate, gate.at, gate.rotation,
                                    part.sheet_mirror ^ gate.reverse_mirror,
                                ));
                            }
                            part.gates = group.gates;
                        } else {
                            page_pins.extend(pin_points(
                                &part.symbol, part.sheet_at, part.sheet_rotation, part.sheet_mirror,
                            ));
                        }
                        parts.push(part);
                    }
                    "sheet" if page == Page::Root && has_hierarchy => {
                        let sheet = property(item, "Sheetname").unwrap_or("");
                        for pin in item.list().iter().filter(|pin| pin.head() == "pin") {
                            if let Some(at) = pin.child("at") {
                                sheet_pins.insert(xy(at)?, format!("{sheet} '{}'", pin.arg(1)));
                            }
                        }
                    }
                    "hierarchical_label" if page != Page::Root => {}
                    "hierarchical_label" => {
                        return Err("A hierarchical label needs an imported child sheet".into());
                    }
                    _ => return Err(unsupported(item, "schematic")),
                }
                Ok(())
            })();
            refusals.note(
                &page_file,
                || describe_placed(item, repeated.then_some((title, full_path.as_str()))),
                result,
            )?;
        }
        for (at, item) in page_no_connects {
            // A marker on a pin of a symbol the import leaves out goes with that
            // symbol, which a warning names.
            let result = if page_pins.contains(&at) || skipped_pins.contains(&at) || attempted_pins.contains(&at) {
                Ok(())
            } else if let Some(pin) = sheet_pins.get(&at) {
                open_sheet_pins.insert(pin.clone());
                Ok(())
            } else {
                Err("KiCad no-connect marker is on no pin of an imported symbol".to_owned())
            };
            if refusals.note(&page_file, || describe(item), result)?.is_some()
                && page_pins.contains(&at)
            {
                no_connects.push((page, at));
            }
        }
        match page {
            Page::Root => {
                document.wires = page_wires;
                document.junctions = page_junctions;
                document.labels = page_labels;
                document.notes = page_notes;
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
                child.notes = page_notes;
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
                child.notes = page_notes;
                child.global_labels = global_labels;
            }
            Page::Instance(_) => {}
        }
    }
    if schematic.is_none() {
        let mut alone: Vec<_> = std::mem::take(&mut footprints).into_iter().collect();
        alone.sort_by(|a, b| crate::footprint::natural_cmp(a.0, b.0));
        let heights = board_only::heights(alone.iter().map(|(_, footprint)| *footprint));
        for (index, (name, footprint)) in alone.into_iter().enumerate() {
            let part = board_only::part(
                index, &heights, name, footprint, &nets, board.layer_count, &mut model_warnings, &mut pad_warnings,
            );
            let Some(mut part) = refusals.note(&pcb_file, || describe(footprint), part)? else {
                continue;
            };
            if footprint.child("tedit").is_some() {
                edit_times += 1;
            }
            part.fitting = fitting_warnings.settle(name, None, &part.footprint_attributes);
            parts.push(part);
        }
        warnings.push(board_only::WARNING.into());
    }
    refusals.note(&pcb_file, || "embedded_files".into(), models::board_store(&pcb, &mut model_warnings))?;
    let embedded_files = model_warnings.take_store();
    // A note puts the document at the notes' version.
    document.refresh_version();
    warnings.extend(note_warnings.into_warnings());
    warnings.extend(fitting_warnings.into_warnings());
    warnings.extend(field_warnings.into_warnings());
    warnings.extend(model_warnings.into_warnings());
    warnings.extend(pad_warnings.into_warnings());
    if !open_sheet_pins.is_empty() {
        warnings.push(format!(
            "KiCad no-connect markers on hierarchical sheet pins are not carried (BREP has no marker for a sheet port left open on purpose): {}",
            open_sheet_pins.into_iter().collect::<Vec<_>>().join(", ")
        ));
    }
    if !worksheets.is_empty() {
        warnings.push(format!(
            "Drawing-sheet templates embedded in schematics are skipped; the title block is drawn in BREP's own frame: {}",
            worksheets.into_iter().collect::<Vec<_>>().join(", ")
        ));
    }
    if edit_times > 0 {
        warnings.push(format!(
            "{edit_times} PCB footprint(s) carry KiCad 5's edit time (tedit), which KiCad ignores; it is not carried"
        ));
    }
    // Only a repeated or multi-file hierarchy reads its references from the
    // instance annotations; a flat project reads each symbol's own.
    let mut earlier = BTreeSet::new();
    if repeated {
        for source in schematic.iter().chain(&child_sources) {
            hierarchy_source::earlier_project_names(source, title, &mut earlier);
        }
    }
    if !earlier.is_empty() {
        let names: Vec<_> = earlier.iter().map(|name| format!("'{name}'")).collect();
        warnings.push(format!(
            "KiCad instance annotations filed under earlier project names ({}) were read by sheet path, as KiCad reads them",
            names.join(", ")
        ));
    }
    let listed = |names: &BTreeSet<String>| {
        let mut names: Vec<_> = names.iter().map(String::as_str).collect();
        names.sort_by(|a, b| crate::footprint::natural_cmp(a, b));
        names.join(", ")
    };
    if !virtual_symbols.is_empty() {
        warnings.push(format!(
            "Symbols that name no net and have no footprint (PWR_FLAG) are not imported; they only quiet KiCad's electrical rule check: {}",
            listed(&virtual_symbols)
        ));
    }
    if !off_board_symbols.is_empty() {
        warnings.push(format!(
            "Schematic symbols KiCad keeps off the board are not imported: {}",
            listed(&off_board_symbols)
        ));
    }
    if !linked_by_reference.is_empty() {
        let flattened = if flattened_ids.is_empty() {
            String::new()
        } else {
            format!(
                "; {} of them carry the footprint ID with ':', '.' and '-' flattened to '_' ('Lib_SOT_23_3' for 'Lib:SOT-23-3') and were matched after the same flattening, which KiCad's own schematic parity check reports as footprint mismatches",
                flattened_ids.len()
            )
        };
        warnings.push(format!(
            "{} PCB footprints carry no schematic path and were linked to the schematic symbols with the same reference{flattened}",
            linked_by_reference.len()
        ));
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
        // A net is in the design when a pad, track, via or zone carries it:
        // KiCad holds a net class on copper that reaches no pad too.
        let names = parts.iter().flat_map(|part| part.pad_nets.values())
            .chain(&track_nets)
            .chain(&via_nets)
            .chain(board.zones.iter().map(|zone| &zone.net));
        let names: BTreeSet<&str> = names
            .filter(|name| !name.is_empty())
            .map(String::as_str)
            .collect();
        // KiCad keeps an assignment to a net the design no longer has (a power
        // symbol's net left only in the library cache, say) and ignores it:
        // so does the import, by name.
        let stale: Vec<(String, String)> = board.rules.net_class_of.iter()
            .filter(|(net, _)| !names.contains(net.as_str()))
            .map(|(net, class)| (net.clone(), class.clone()))
            .collect();
        if !stale.is_empty() {
            for (net, _) in &stale {
                board.rules.net_class_of.remove(net);
            }
            warnings.push(format!(
                "KiCad net class assignments name nets that are not in the design; they are ignored, as KiCad ignores them: {}",
                stale.iter().map(|(net, class)| format!("'{net}' to '{class}'")).collect::<Vec<_>>().join(", ")
            ));
        }
        // With the project's net classes refused, every assignment names a
        // class that is not there: that refusal is the cause, named once.
        if !refusals.list.iter().any(|refusal| refusal.item == "net_settings classes") {
            refusals.note(&pro_file, || "net class assignments".into(), project_net_classes::check_assignments(&board.rules, &names))?;
        }
    }
    board.embedded_files = embedded_files;
    document.replace_board(board);
    // KiCad lets a power symbol's '#' reference repeat (on two sheets, say):
    // it is on no board and annotation leaves it alone. BREP keeps one
    // reference per part, so each repeat takes the first free '_2', '_3'.
    let mut used: BTreeSet<String> = parts.iter().map(|part| part.reference.clone()).collect();
    let mut renamed = Vec::new();
    for power in &mut power_symbols {
        if used.insert(power.reference.clone()) {
            continue;
        }
        let new = (2..).map(|n| format!("{}_{n}", power.reference)).find(|name| !used.contains(name)).unwrap();
        renamed.push(format!("'{}' to '{new}'", power.reference));
        used.insert(new.clone());
        power.reference = new;
    }
    if !renamed.is_empty() {
        let shown = renamed.iter().take(5).cloned().collect::<Vec<_>>().join(", ");
        let more = if renamed.len() > 5 { format!(" and {} more", renamed.len() - 5) } else { String::new() };
        warnings.push(format!(
            "{} KiCad power symbol references repeat (KiCad allows it; BREP keeps one per symbol), so the repeats are renumbered: {shown}{more}",
            renamed.len()
        ));
    }
    Ok(Project {
        parts,
        power_symbols,
        document,
        track_nets,
        via_nets,
        no_connects,
        warnings,
        edition: version,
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

/// Put a placed component on its page: the root, the one child sheet, or its
/// template slot on a repeated sheet's instance.
/// Where the pins of `symbol` placed at `at`, turned `rotation` and mirrored
/// as `mirror` says ([`crate::Component::mirror`]), land on the sheet.
fn pin_points(symbol: &Symbol, at: Point, rotation: u8, mirror: bool) -> Vec<Point> {
    symbol
        .pins
        .iter()
        .map(|pin| placed_pin(pin.at, at, rotation, mirror))
        .collect()
}

fn placed_pin(pin: Point, at: Point, rotation: u8, mirror: bool) -> Point {
    let pin = if mirror { Point::new(-pin.x, pin.y) } else { pin };
    pin.rotate(rotation).offset(at)
}

/// The native mirror and quarter turns of a placed KiCad symbol, given the
/// turns its `(at ...)` angle reads as. KiCad turns the symbol first and then
/// mirrors it on the sheet (`(mirror y)` left to right, `(mirror x)` top to
/// bottom), measured with KiCad 9.0.9; the native mirror comes before the turn
/// ([`crate::Component::mirror`]), so a mirrored symbol's turn runs the other
/// way, and `(mirror x)` is `(mirror y)` turned a half.
fn mirror_pose(item: &Expr, turns: u8) -> Result<(bool, u8), String> {
    if let Some(mirror) = item.child("mirror")
        && mirror.list().len() != 2
    {
        return Err(format!("KiCad symbol mirror {} names more than one axis", describe(mirror)));
    }
    match item.child("mirror").map(|m| m.arg(1)) {
        None => Ok((false, turns)),
        Some("y") => Ok((true, (4 - turns % 4) % 4)),
        Some("x") => Ok((true, (6 - turns % 4) % 4)),
        Some(other) => Err(format!("KiCad symbol mirror '{other}' is not 'x' or 'y'")),
    }
}

/// Mirror a just-placed component as its KiCad symbol is: the pose is already
/// turned for the mirror ([`mirror_pose`]).
fn set_fitting(document: &mut Document, id: Uuid, fitting: crate::Fitting) {
    if fitting.is_fitted() {
        return;
    }
    if let Some(component) = document.components.iter_mut().find(|c| c.id == id) {
        component.fitting = fitting;
    }
    document.refresh_version();
}

fn set_mirror(document: &mut Document, id: Uuid, mirror: bool) {
    let Some(component) = document.components.iter_mut().find(|c| c.id == id).filter(|_| mirror) else {
        return;
    };
    component.mirror = true;
    let component = component.clone();
    // A power symbol's net flag sits on its pin: it moves with the pin.
    for label in &mut document.labels {
        if let Some(pin) = label
            .terminal
            .as_ref()
            .filter(|t| t.component == id)
            .and_then(|t| component.symbol.pins.iter().find(|p| p.number == t.pin))
        {
            label.at = component.pin_at(pin);
        }
    }
    document.refresh_version();
}

/// Mark the pins of `drawing` that sit on `points` as meant to be left open.
fn mark_no_connects(drawing: &mut Document, points: &[Point]) {
    let marks: Vec<Terminal> = drawing
        .components
        .iter()
        .flat_map(|component| {
            component
                .symbol
                .pins
                .iter()
                .filter(|pin| points.contains(&component.pin_at(pin)))
                .map(|pin| Terminal {
                    component: component.id,
                    pin: pin.number.clone(),
                })
        })
        .collect();
    drawing.no_connects.extend(marks);
}

fn put_on_page(document: &mut Document, id: Uuid, page: Page, slot: Option<Uuid>) {
    match page {
        Page::Root => {}
        Page::Child => {
            document.hierarchy.as_mut().unwrap().child.components.insert(id);
        }
        Page::Instance(instance) => {
            let hierarchy = document.repeated_hierarchy.as_mut().unwrap();
            let instance = hierarchy
                .all_instances_mut()
                .find(|page| page.id == instance)
                .unwrap();
            instance
                .components
                .insert(slot.expect("a repeated component has a template slot"), id);
        }
    }
}

/// The parts whose pads KiCad joins in a way worth naming once.
#[derive(Default)]
struct PadWarnings {
    /// Parts with pads numbered as no pin and on no net, imported unconnected.
    mechanical: BTreeSet<String>,
    /// Parts with several pads of one number, joined as one connection.
    repeated: BTreeSet<String>,
    /// Parts with a paste opening that KiCad keeps on a net it cannot carry.
    paste_nets: BTreeSet<String>,
    /// Parts whose reference text is not kept exactly.
    reference_text: field_text::Warnings,
    /// Footprint texts besides the reference that are not kept.
    footprint_texts: field_text::Warnings,
}

impl PadWarnings {
    fn into_warnings(self) -> Vec<String> {
        let list = |set: BTreeSet<String>| set.into_iter().collect::<Vec<_>>().join(", ");
        let mut warnings = Vec::new();
        if !self.mechanical.is_empty() {
            warnings.push(format!(
                "PCB pads numbered as no symbol pin and on no net are imported as unconnected mechanical pads: {}",
                list(self.mechanical)
            ));
        }
        if !self.repeated.is_empty() {
            warnings.push(format!(
                "PCB pads sharing a number are joined as one connection, as KiCad joins them: {}",
                list(self.repeated)
            ));
        }
        if !self.paste_nets.is_empty() {
            warnings.push(format!(
                "PCB paste openings with no copper keep the net KiCad gives them, which they connect nothing to: {}",
                list(self.paste_nets)
            ));
        }
        warnings.extend(self.reference_text.into_warnings());
        warnings.extend(self.footprint_texts.into_warnings());
        warnings
    }
}

/// A pad as a refusal names it: by number, or, when it has none, by its place
/// among the footprint's pads and its position in the footprint.
fn pad_name(reference: &str, index: usize, pad: &Expr) -> String {
    match pad.arg(1) {
        "" => format!("{reference} unnumbered pad {}{}", index + 1, super::pad_at(pad)),
        number => format!("{reference} pad {number}"),
    }
}

fn read_part(
    value: &str,
    (sheet_at, sheet_rotation): (Point, u8),
    node: &Expr,
    reference: &str,
    symbol: Symbol,
    nets: &BTreeMap<String, String>,
    layer_count: u8,
    model_warnings: &mut models::ModelWarnings,
    pad_warnings: &mut PadWarnings,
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
    let locked = node.child("locked").is_some_and(|flag| scalar(flag, "yes"));
    if locked {
        pad_warnings.footprint_texts.note("Parts locked in KiCad can be moved here; the lock is kept for a KiCad export", reference);
    }
    let embedded = models::embedded(node, reference, model_warnings)?;
    let model = models::read(node, reference, &embedded, model_warnings)?;
    for field in node.list().iter().skip(2) {
        match field.head() {
            "at" | "layer" | "uuid" | "path" | "sheetname" | "sheetfile" | "descr" | "tags"
            | "property" | "fp_line" | "fp_rect" | "fp_circle" | "fp_arc" | "fp_poly"
            | "fp_text" | "pad" | "embedded_fonts" | "model" | "embedded_files" => {}
            "duplicate_pad_numbers_are_jumpers" if scalar(field, "no") => {}
            // A KiCad 5 footprint's edit time, which KiCad 9 and 10 read and
            // ignore; the import counts them in one warning.
            "tedit" => {}
            "units" if units::footprint_metadata(field, &symbol) => {}
            "attr" | "net_tie_pad_groups" | "locked" => {}
            // One on a user layer is on no film, and is named with the other
            // drawings left out.
            "dimension" if kept::on_user_layer(field) => {}
            "point" => pad_warnings.footprint_texts.note("Footprint points, which are on no film, are left out, so an exported project is without them", reference),
            _ => return Err(format!("{reference}: {}", unsupported(field, "footprint"))),
        }
    }
    let footprint_attributes = fitting::footprint(node, reference)?;
    // Pads as KiCad joins them: every pad numbered as a pin of the symbol is
    // that pin, so pads repeating a number are one connection (a shield's
    // several tabs). A pad numbered as no pin, or not numbered, and on no net
    // is a mechanical pad (a receptacle's shell); one on a net is refused.
    let pins: BTreeSet<&str> = symbol.pins.iter().map(|p| p.number.as_str()).collect();
    let mut pad_nets: BTreeMap<String, String> = BTreeMap::new();
    // The nets KiCad keeps on paste openings, in the order the footprint reader
    // takes them.
    let mut opening_nets = Vec::new();
    for (index, pad) in node.list().iter().filter(|e| e.head() == "pad").enumerate() {
        let number = pad.arg(1);
        check_pad(pad, layer_count)
            .map_err(|error| format!("{}: {error}", pad_name(reference, index, pad)))?;
        let net = net_of(pad, nets)?;
        if super::paste_only(pad) {
            if !net.is_empty() {
                pad_warnings.paste_nets.insert(reference.to_owned());
            }
            opening_nets.push(net);
            continue;
        }
        if !pins.contains(number) {
            if !net.is_empty() && number.is_empty() {
                return Err(format!(
                    "{}: PCB pad is on net '{net}', but has no number to name a symbol pin to carry it",
                    pad_name(reference, index, pad)
                ));
            }
            if !net.is_empty() {
                return Err(format!(
                    "{reference}: PCB pad '{number}' is on net '{net}', but the symbol has no pin '{number}' to carry it"
                ));
            }
            pad_warnings.mechanical.insert(reference.to_owned());
            continue;
        }
        match pad_nets.get(number) {
            None => {
                pad_nets.insert(number.to_owned(), net);
            }
            Some(first) if *first != net => {
                return Err(format!(
                    "{reference}: PCB pads '{number}' are on different nets, '{first}' and '{net}'"
                ));
            }
            Some(_) => {
                pad_warnings.repeated.insert(reference.to_owned());
            }
        }
    }
    let frame = FootprintFrame {
        board_angle: -90. * f64::from(board_rotation),
        bottom: board_bottom,
    };
    let (mut footprint, warnings) =
        super::footprint_in_frame(node, frame).map_err(|error| format!("{reference}: {error}"))?;
    let board_reference = field_text::read(node, frame, "Reference", reference, &mut pad_warnings.reference_text)?
        .ok_or_else(|| format!("{reference}: the footprint has no Reference property"))?;
    let board_value = field_text::read(node, frame, "Value", reference, &mut pad_warnings.reference_text)?;
    // The board prints and writes the part's value, the symbol's: a
    // footprint saying another, shown or hidden, is not kept.
    if board_value.is_some() && property(node, "Value").is_ok_and(|placed| placed != value) {
        pad_warnings.reference_text.note("Footprint value differing from the symbol's value is printed and written back as the symbol's", reference);
    }
    footprint.texts = footprint_texts::texts(node, frame, reference, &mut pad_warnings.footprint_texts)?;
    let board_fields = footprint_texts::fields(node, frame, &footprint.texts, reference, &mut pad_warnings.footprint_texts)?;
    footprint_texts::note_unresolved(&footprint.texts, &board_fields, reference, &mut pad_warnings.footprint_texts);
    footprint_texts::note_drawings_left_out(node, reference, &mut pad_warnings.footprint_texts);
    footprint.model = model;
    footprint.embedded = embedded;
    for (aperture, net) in footprint.apertures.iter_mut().zip(opening_nets) {
        aperture.net = net;
    }
    if !warnings.is_empty() {
        return Err(format!("{reference}: {}", warnings.join(", ")));
    }
    if pins != pad_nets.keys().map(String::as_str).collect() {
        return Err(format!(
            "{reference}: embedded symbol pins and PCB pad numbers differ"
        ));
    }
    Ok(Part {
        reference: reference.to_owned(),
        value: value.to_owned(),
        page: Page::Root,
        slot: None,
        symbol,
        footprint,
        sheet_at,
        sheet_rotation,
        sheet_mirror: false,
        gates: Vec::new(),
        board_at: xy(at)?,
        board_rotation,
        board_bottom,
        board_reference,
        board_value,
        board_fields,
        pad_nets,
        fitting: crate::Fitting::default(),
        footprint_attributes,
        fields: BTreeMap::new(),
        locked,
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
            // The pad's own connection to its net's zones, KiCad's 0 to 3.
            "zone_connect"
                if setting.list().len() == 2
                    && crate::board::zones::PadZoneConnection::from_kicad(setting.arg(1)).is_some() => {}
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
        // An unplated hole is drilled through every layer. KiCad writes it on
        // `*.Cu` and `*.Mask`; one on no copper layer is taken only when it is
        // a drill with no copper round it either way.
        "np_thru_hole" if layers.iter().all(|name| matches!(*name, "*.Mask" | "F.Mask" | "B.Mask")) => {
            let numbers = |head: &str| -> Vec<f64> {
                pad.child(head).map_or(vec![], |e| e.list().iter().skip(1).filter_map(|x| x.atom().parse().ok()).collect())
            };
            let (size, drill) = (numbers("size"), numbers("drill"));
            let drill_height = drill.get(1).or(drill.first());
            matches!((size.as_slice(), drill.first(), drill_height), ([w, h], Some(dw), Some(dh)) if w <= dw && h <= dh)
        }
        "thru_hole" | "np_thru_hole" => {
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
        "smd" | "connect" if super::paste_only(pad) => true,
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

/// Report user-supplied aliases while retaining the standard layer names.
fn copper_layer_names(pcb: &Expr) -> Option<String> {
    let dropped: Vec<_> = pcb
        .child("layers")?
        .list()
        .iter()
        .skip(1)
        .filter(|entry| entry.arg(1).ends_with(".Cu"))
        .filter_map(|entry| {
            let name = entry.arg(1);
            let user = entry.arg(3);
            (!user.is_empty() && user != name).then(|| format!("{name} name '{user}'"))
        })
        .collect();
    (!dropped.is_empty()).then(|| {
        format!(
            "KiCad copper layer aliases were not imported (the layers keep their standard names): {}",
            dropped.join(", ")
        )
    })
}

fn read_board(
    root: &Expr,
    text: &str,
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
    let mut kept = crate::board::kept::Kept::default();
    let mut left = kept::Left::default();
    let (stackup, mut stackup_settings, mut stack_warnings) = refusals
        .note(pcb_file, || "setup stackup".into(), stackup::read(setup, thickness, layer_count, &mut kept.colours))?
        .unwrap_or_default();
    for (index, entry) in (0..layer_count).zip(copper_entries) {
        if let Some(kind) = refusals.note(
            pcb_file,
            || format!("layer {}", entry.arg(1)),
            stackup::copper_type(entry),
        )? && kind != crate::board::stackup::CopperLayerType::Signal
        {
            stackup_settings.copper_types.insert(index, kind);
        }
    }
    let mut rules = read_rules(settings, edition, refusals, pro_file, &mut stack_warnings, &mut kept)?;
    rules.mask_expansion = 0;
    for item in setup.list().iter().skip(1) {
        let result = (|| -> Result<(), String> {
            match item.head() {
                "pad_to_mask_clearance" => rules.mask_expansion = um(item.number(1)?),
                "stackup" | "pcbplotparams" => {}
                "aux_axis_origin" | "grid_origin" => kept::origin(item, &mut kept)?,
                // Opening Board Setup in KiCad 10 can materialize an empty block.
                "zone_defaults" if edition == 10 && item.list().len() == 1 => {}
                "allow_soldermask_bridges_in_footprints" if scalar(item, "no") => {}
                "capping" | "filling" => board_constraints::via_treatment(&mut rules.via_protection, item)?,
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
    // An omitted protection and explicitly "no" both leave a via untreated.
    // Keep an explicit per-via "no" when it overrides an enabled board default.
    rules.via_protection.capping = rules.via_protection.capping.filter(|enabled| *enabled);
    rules.via_protection.filling = rules.via_protection.filling.filter(|enabled| *enabled);
    let mut board = Board {
        outline: Vec::new().into(),
        layer_count,
        stackup,
        stackup_settings,
        rules,
        ..Default::default()
    };
    let mut tracks = vec![];
    let mut vias = vec![];
    let mut profile = outline::Profile::default();
    // The rule areas KiCad places parts in; a repeated id is changed below.
    let mut placing = vec![];
    let mut sources = None;
    let mut lists = 0;
    for item in root.list().iter().skip(1) {
        let index = lists;
        lists += usize::from(matches!(item, Expr::List(_)));
        let result = (|| -> Result<(), String> {
            match item.head() {
                "version" | "generator" | "generator_version" | "general" | "paper" | "title_block"
                // The board's own embedded files are read with the
                // footprints that use them ([`models::board_store`]).
                | "layers" | "setup" | "net" | "footprint" | "embedded_fonts" | "embedded_files" => {}
                kind if kind.starts_with("gr_") && field(item, "layer")? == "Edge.Cuts" => {
                    profile.add(item)?;
                    kept::note_flags(item, &mut left);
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
                    kept::note_flags(item, &mut left);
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
                    {
                        return Err("unsupported via span, padstack or tenting override".into());
                    }
                    let mut via = Via::through(
                        xy(item.required("at")?)?,
                        um(item.required("size")?.number(1)?),
                        um(item.required("drill")?.number(1)?),
                    );
                    for field in item.list().iter().skip(1) {
                        match field.head() {
                            "at" | "size" | "drill" | "layers" | "net" | "uuid" | "locked" | "free" => {}
                            "capping" | "filling" => board_constraints::via_treatment(&mut via.protection, field)?,
                            "covering" | "plugging" if side_pair(field, "no") => {}
                            "tenting" => return Err("unsupported via tenting override".into()),
                            _ => return Err(unsupported(field, "via padstack or treatment")),
                        }
                    }
                    via.protection.capping = via.protection.capping.filter(|enabled| {
                        *enabled || board.rules.via_protection.capping == Some(true)
                    });
                    via.protection.filling = via.protection.filling.filter(|enabled| {
                        *enabled || board.rules.via_protection.filling == Some(true)
                    });
                    board.vias.push(via);
                    vias.push(net_of(item, nets)?);
                    kept::note_flags(item, &mut left);
                }
                "zone" if item.child("keepout").is_some() => {
                    let area = board_constraints::rule_area(item, &board)?;
                    if kept::places_parts(item) {
                        placing.push(board.rule_areas.len());
                    }
                    board.rule_areas.push(area);
                    kept::note_flags(item, &mut left);
                }
                "zone" => {
                    board.zones.push(read_zone(item, nets, &board)?);
                    kept::note_flags(item, &mut left);
                }
                _ if kept::board_item(item, index, text, &mut sources, &mut kept, &mut left) => {}
                _ => return Err(unsupported(item, "PCB")),
            }
            Ok(())
        })();
        refusals.note(pcb_file, || describe(item), result)?;
    }
    // A segment shorter than a micrometre (KiCad keeps such router remnants
    // and its DRC is silent) is one point at BREP's resolution: both its
    // ends are that point, so taking it away opens no gap. Where it meets no
    // other track end or via of its net (it may sit on a pad or along a
    // track), its position is named.
    let dots: Vec<usize> = (0..board.tracks.len())
        .filter(|&i| {
            // A two-point segment whose points round together keeps one point.
            let points = &board.tracks[i].points;
            points.len() < 2 || points.windows(2).any(|s| s[0] == s[1])
        })
        .collect();
    if !dots.is_empty() {
        let mut alone = Vec::new();
        for &i in &dots {
            let at = board.tracks[i].points[0];
            let joined = (0..board.tracks.len()).any(|j| {
                j != i
                    && tracks[j] == tracks[i]
                    && !dots.contains(&j)
                    && board.tracks[j].points.first().zip(board.tracks[j].points.last()).is_some_and(|(a, b)| *a == at || *b == at)
            }) || board.vias.iter().zip(&vias).any(|(via, net)| via.at == at && *net == tracks[i]);
            if !joined {
                alone.push(format!("({}, {})", at.x as f64 / 1000., at.y as f64 / 1000.));
            }
        }
        for &i in dots.iter().rev() {
            board.tracks.remove(i);
            tracks.remove(i);
        }
        let alone = if alone.is_empty() {
            String::new()
        } else {
            format!("; these met no other track end or via of their net: {}", alone.join(", "))
        };
        stack_warnings.push(format!(
            "{} PCB track segments shorter than 1 µm were dropped; each is one point at BREP's micrometre grid, so no gap opens{alone}",
            dots.len()
        ));
    }
    // KiCad loads zones that repeat a UUID (one pour's islands saved as several
    // zone blocks) as zones of their own. Each repeat here takes the next free
    // id after the one it repeats, which sorts where that one does in KiCad's
    // UUID tie-break below.
    let mut taken: BTreeSet<Uuid> = board.zones.iter().map(|z| z.id).chain(board.rule_areas.iter().map(|a| a.id)).collect();
    let mut seen = BTreeSet::new();
    let mut repeats = 0;
    let ids = board.zones.iter_mut().map(|z| &mut z.id).chain(board.rule_areas.iter_mut().map(|a| &mut a.id));
    for id in ids {
        if !seen.insert(*id) {
            let mut next = id.as_u128();
            while taken.contains(&Uuid::from_u128(next)) {
                next = next.wrapping_add(1);
            }
            *id = Uuid::from_u128(next);
            taken.insert(*id);
            seen.insert(*id);
            repeats += 1;
        }
    }
    if repeats > 0 {
        stack_warnings.push(format!(
            "{repeats} PCB zones repeat the UUID of another zone; each is kept as a zone of its own under a new id, as KiCad keeps them"
        ));
    }
    // Omitted priority is zero in KiCad. Where competing nets have only
    // implicit priorities, retain its UUID tie-break instead of drawing order.
    let mut first_nets = BTreeMap::new();
    let mut competing = BTreeSet::new();
    for zone in &board.zones {
        if first_nets.insert(zone.layer, &zone.net).is_some_and(|net| net != &zone.net) {
            competing.insert(zone.layer);
        }
    }
    for zone in &mut board.zones {
        if competing.contains(&zone.layer) {
            zone.priority.get_or_insert(0);
        }
    }
    refusals.note(pcb_file, || "Edge.Cuts".into(), profile.place(&mut board))?;
    kept.placement_areas = placing.into_iter().map(|index| board.rule_areas[index].id).collect();
    stack_warnings.extend(kept::warnings(&kept, &left));
    board.kept = kept;
    Ok((board, tracks, vias, stack_warnings))
}

fn scalar(item: &Expr, value: &str) -> bool {
    item.list().len() == 2 && item.arg(1) == value
}

fn side_pair(item: &Expr, value: &str) -> bool {
    item.list().len() == 3
        && ["front", "back"].iter().all(|side| item.child(side).is_some_and(|side| scalar(side, value)))
}

/// KiCad's copper-to-edge clearance when a project does not save one, in µm.
const KICAD_DEFAULT_EDGE_CLEARANCE: i32 = 500;
/// KiCad 9.0.9's and 10.0.9's hole clearance, from a drill's wall to copper of
/// another net, when the project saves none, in micrometres.
const KICAD_DEFAULT_HOLE_CLEARANCE: i32 = 250;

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
            | "filled_areas_thickness"
            | "priority"
            | "locked" => {}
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
    if let Some(id) = item.child("uuid") {
        zone.id = Uuid::parse_str(id.arg(1)).map_err(|_| format!("zone {net} has an invalid UUID"))?;
    }
    if let Some(priority) = item.child("priority") {
        zone.priority = Some(priority.arg(1).parse().ok().filter(|_| {
            priority.list().len() == 2
                && item.list().iter().filter(|field| field.head() == "priority").count() == 1
        }).ok_or_else(|| format!("zone {net} has an invalid priority"))?);
    }
    zone.min_width = um(item.required("min_thickness")?.number(1)?);
    // How the zone joins its own net's pads, and its own clearance, which
    // the fill keeps where it is larger than the net classes' (as KiCad does).
    let connect = item.required("connect_pads")?;
    for setting in connect.list().iter().skip(1) {
        match (setting.atom(), setting.head()) {
            ("thru_hole_only", _) => zone.pad_connection = crate::board::zones::PadConnection::ThroughHole,
            ("yes", _) => zone.pad_connection = crate::board::zones::PadConnection::Solid,
            ("", "clearance") => {}
            ("", head) => return Err(format!("zone {net} has unsupported connect_pads field '{head}'")),
            (mode, _) => {
                return Err(format!(
                    "zone {net} has unsupported connect_pads mode '{mode}' (thermal reliefs on every pad or on through-hole pads only, and solid pads, are supported)"
                ));
            }
        }
    }
    if !connect.list().iter().skip(1).any(|setting| !setting.atom().is_empty()) {
        zone.pad_connection = crate::board::zones::PadConnection::Every;
    }
    let clearance = connect.required("clearance")?.number(1)?;
    if !(0. ..=100_000.).contains(&clearance) {
        return Err(format!("zone {net} has unsupported connect_pads clearance {clearance} mm"));
    }
    // The export writes a zone with no clearance of its own at the board's
    // minimum clearance, so that value is kept as no clearance of its own.
    let clearance = um(clearance);
    zone.clearance = (clearance != board.rules.min_clearance()).then_some(clearance);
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
    warnings: &mut Vec<String>,
    kept: &mut crate::board::kept::Kept,
) -> Result<DesignRules, String> {
    let net_settings = &settings["net_settings"];
    let mut rules = DesignRules {
        net_class_of: refusals
            .note(file, || "net_settings assignments".into(), project_net_classes::read_assignments(net_settings))?
            .unwrap_or_default(),
        // A project that saves no copper-to-edge clearance gets KiCad's own
        // default, 0.5 mm, as KiCad 9.0.9 and 10.0.9 fill and check it (and
        // write it on the next save); BREP's own default is for boards made here.
        edge_clearance: KICAD_DEFAULT_EDGE_CLEARANCE,
        // Likewise the hole clearance, 0.25 mm: KiCad keeps a pour that far from
        // another net's drill wall, so a via's drill can decide a neck its
        // copper would not.
        hole_to_copper_clearance: KICAD_DEFAULT_HOLE_CLEARANCE,
        ..Default::default()
    };
    saved_defaults::check_project_rules(settings, edition, refusals, file)?;
    let mut class_warnings = Vec::new();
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
                class_warnings.extend(project_net_classes::check_class_fields(name, class, kept)?);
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
    if refusals.note(file, || "net_settings classes".into(), classes)?.is_some() {
        warnings.extend(class_warnings);
    }
    if let Some(value) = settings.pointer("/board/design_settings/rules") {
        let fields = value.as_object().ok_or("invalid project board rules")?;
        for (key, value) in fields {
            let result = (|| -> Result<(), String> {
                let floor = match key.as_str() {
                    "min_track_width" => Some(&mut rules.min_track_width),
                    "min_via_diameter" => Some(&mut rules.min_via_diameter),
                    "min_through_hole_diameter" => Some(&mut rules.min_through_hole_diameter),
                    _ => None,
                };
                if let Some(floor) = floor {
                    let value = value.as_f64().filter(|value| (0. ..=1000.).contains(value))
                        .ok_or_else(|| format!("invalid board rule {key}"))?;
                    *floor = Some(um(value));
                    return Ok(());
                }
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
                    "min_silk_clearance" => &mut rules.silk_clearance,
                    "min_hole_clearance" => &mut rules.hole_to_copper_clearance,
                    "min_hole_to_hole" => &mut rules.min_hole_spacing,
                    "min_via_annular_width" => &mut rules.min_annular_ring,
                    _ if saved_defaults::board_rule(edition, key, value) => return Ok(()),
                    _ if kept::board_rule(key, value) => {
                        kept.rules.insert(key.clone(), value.clone());
                        return Ok(());
                    }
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
