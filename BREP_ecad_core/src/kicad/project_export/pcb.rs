use super::{Definition, Edition, Ids, Project, angle, mm, profile, quoted, xy};
use crate::board::profile::{ProfileEdge, ProfilePoint, ProfileRing};
use crate::board::field_text::{Justify, FieldText, Vertical};
use crate::board::footprint_texts::PlacedField;
use crate::board::stackup::{CopperLayerType, DielectricKind, EdgeConnector, Settings, Stackup};
use crate::board::{
    Board, COPPER_THICKNESS, DesignRules, MASK_OVER_COPPER, Pad, PadShape, Placement,
    SUBSTRATE_THICKNESS, Track, layer_name,
};
use crate::graphic::{GraphicLayer, GraphicShape, LayerGraphic};
use crate::kicad::FootprintFrame;
use crate::{Component, Point};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

#[derive(Clone, Copy)]
struct FootprintOutput {
    frame: FootprintFrame,
    reverse_template: bool,
    /// The placed part's fitting, written in the footprint's attributes as
    /// its symbol writes it, so KiCad's schematic parity check agrees. The
    /// library copy carries none.
    fitting: crate::Fitting,
}

enum Net<'a> {
    Unconnected,
    Named(&'a str),
    Numbered(usize, &'a str),
}

impl Net<'_> {
    fn pad_field(&self) -> String {
        match self {
            Self::Numbered(number, name) => format!(" (net {number} {})", quoted(name)),
            _ => self.field(),
        }
    }

    fn zone_fields(&self) -> String {
        match self {
            Self::Named(name) => format!("(net {})", quoted(name)),
            Self::Numbered(number, name) => format!("(net {number}) (net_name {})", quoted(name)),
            Self::Unconnected => "(net \"\")".into(),
        }
    }

    fn field(&self) -> String {
        match self {
            Self::Named(name) => format!(" (net {})", quoted(name)),
            Self::Numbered(number, _) => format!(" (net {number})"),
            Self::Unconnected => String::new(),
        }
    }
}

#[derive(Default)]
struct BoardNets<'a> {
    numbers: BTreeMap<&'a str, usize>,
}

impl<'a> BoardNets<'a> {
    fn new(project: &'a Project<'_>) -> Self {
        if project.edition == Edition::Ten {
            return Self::default();
        }
        let names: BTreeSet<_> = project
            .parts
            .iter()
            .flat_map(|part| part.nets.values())
            .chain(&project.track_nets)
            .chain(&project.via_nets)
            .chain(project.document.board.zones.iter().map(|zone| &zone.net))
            .chain(project.document.board.placements.iter().flat_map(|p| p.footprint.apertures.iter().map(|a| &a.net)))
            .map(String::as_str)
            .filter(|name| !name.is_empty())
            .collect();
        Self {
            numbers: names.into_iter().zip(1..).collect(),
        }
    }

    fn net<'b>(&self, name: &'b str) -> Net<'b> {
        if name.is_empty() {
            Net::Unconnected
        } else if let Some(&number) = self.numbers.get(name) {
            Net::Numbered(number, name)
        } else {
            Net::Named(name)
        }
    }

    fn write_table(&self, out: &mut String) {
        for (name, number) in &self.numbers {
            writeln!(out, "  (net {number} {})", quoted(name)).unwrap();
        }
    }
}

impl FootprintOutput {
    fn point(self, point: Point) -> Point {
        if self.reverse_template {
            Point::new(-point.x, -point.y)
        } else {
            self.frame.point(point)
        }
    }
}

pub(super) fn check_board(board: &Board, edition: Edition) -> Result<(), String> {
    if board.layer_count % 2 != 0
        || board.layer_count < 2
        || (board.layer_count > 2 && board.stackup.is_none())
    {
        return Err(format!(
            "KiCad export needs a rigid stack of an even number of copper layers from 2 to {} with authored dimensions for all inner layers",
            crate::board::MAX_COPPER_LAYERS
        ));
    }
    if let Some(stack) = &board.stackup {
        check_stack(stack)?;
    }
    if edition == Edition::Ten && board.stackup_settings.castellated_pads {
        // KiCad 10 drops this board-level setting when it writes the board.
        return Err("KiCad 10 export cannot preserve the board stackup setting 'castellated_pads'. Export as KiCad 9 to keep it.".into());
    }
    if board.profile_is_curved() {
        profile::check(board, edition)?;
    }
    if board
        .outline
        .polygon()
        .is_some_and(|points| points.len() < 3)
    {
        return Err("KiCad export needs a closed board outline".into());
    }
    if !board.graphics.is_empty() {
        return Err("KiCad export of standalone PCB graphics is outside this slice".into());
    }
    if board.vias.iter().any(|via| via.span.is_some()) {
        return Err("KiCad export of an explicit via span is outside this slice".into());
    }
    let rules = &board.rules;
    if edition == Edition::Nine {
        let mut capping = rules.via_protection.capping == Some(true);
        let mut filling = rules.via_protection.filling == Some(true);
        for via in &board.vias {
            capping |= via.protection.capping == Some(true);
            filling |= via.protection.filling == Some(true);
        }
        let treatment = match (capping, filling) {
            (true, true) => Some("capping and filling"),
            (true, false) => Some("capping"),
            (false, true) => Some("filling"),
            (false, false) => None,
        };
        if let Some(treatment) = treatment {
            return Err(format!("KiCad 9 export cannot preserve via {treatment}. Export as KiCad 10 to keep it."));
        }
    }
    if let Some((net, _)) = rules.net_widths.first_key_value() {
        return Err(format!("KiCad export cannot preserve net width overrides on '{net}'"));
    }
    let defaults = DesignRules::default();
    if rules.routing_grid != defaults.routing_grid
        || rules.autoroute_vias != defaults.autoroute_vias
    {
        return Err(
            "KiCad export cannot carry the customized native autorouter grid or via policy".into(),
        );
    }
    Ok(())
}

fn check_stack(stack: &Stackup) -> Result<(), String> {
    // KiCad's parser saturates board units at INT_MAX minus ten nanometres.
    if stack.finished_nm() > i32::MAX as u64 - 10 {
        return Err("KiCad export cannot preserve the overall physical stack thickness".into());
    }
    if crate::kicad::project::matches_implicit_stack(stack) {
        return Err("KiCad export cannot preserve an explicit stack equivalent to the native implicit two-layer stack".into());
    }
    for (index, dielectric) in stack.layers().dielectric.iter().enumerate() {
        if dielectric.material.as_ref().is_none_or(|material| {
            material.eq_ignore_ascii_case("Not specified") || material.chars().any(char::is_control)
        }) {
            return Err(format!(
                "KiCad export needs a specified material for dielectric {}",
                index + 1
            ));
        }
        for (name, value) in [
            ("epsilon_r", dielectric.epsilon_r),
            ("loss_tangent", dielectric.loss_tangent),
        ] {
            if value.is_none_or(|value| !kicad_saves_electrical_value(value)) {
                return Err(format!(
                    "KiCad export cannot preserve dielectric {} {name} after save",
                    index + 1
                ));
            }
        }
    }
    Ok(())
}

fn kicad_saves_electrical_value(value: f64) -> bool {
    // KiCad saves dielectrics with ten significant digits, or with sixteen
    // decimal places for values at or below 0.0001.
    let saved = if value <= 0.0001 {
        format!("{value:.16}")
    } else {
        format!("{value:.9e}")
    };
    saved.parse::<f64>().ok() == Some(value)
}

pub(super) fn check_part(component: &Component, placement: &Placement) -> Result<(), String> {
    let reference = &component.reference;
    let footprint = &placement.footprint;
    if component.pads.as_ref() != Some(footprint) {
        return Err(format!(
            "{reference}: the assembly footprint and board placement need to be synchronized"
        ));
    }
    if footprint.courtyard_margin.is_some() {
        return Err(format!(
            "{reference}: KiCad export of custom courtyard margins is outside this slice"
        ));
    }
    let pins: BTreeSet<_> = component
        .symbol
        .pins
        .iter()
        .map(|pin| &pin.number)
        .collect();
    let pads: BTreeSet<_> = footprint.pads.iter().map(|pad| &pad.number).collect();
    // Pads that repeat a pin's number are one connection, and a pad numbered
    // as no pin is on no net, as KiCad reads them; every pin needs a pad.
    if !pins.is_subset(&pads) {
        return Err(format!(
            "{reference}: KiCad export needs a pad for every symbol pin"
        ));
    }
    let openings = footprint.apertures.iter().enumerate().map(|(index, a)| (format!("paste opening {}", index + 1), &a.pad));
    for (name, pad) in footprint.pads.iter().map(|pad| (format!("pad {}", pad.number), pad)).chain(openings) {
        if pad.vias.is_some()
            || pad.layers.paste_windows.is_some()
            || pad.shape == PadShape::Custom
        {
            return Err(format!(
                "{reference} {name}: KiCad export of the padstack, custom copper or paste windows is outside this slice"
            ));
        }
        if pad.shape == PadShape::Circle && pad.size.x != pad.size.y
            || pad.shape == PadShape::RoundRect && pad.effective_corner_radius() <= 0
        {
            return Err(format!(
                "{reference} {name}: the pad shape cannot be reproduced in KiCad"
            ));
        }
    }
    for item in &footprint.graphics {
        if let GraphicShape::Text { text, .. } = &item.shape
            && (text.trim() != text || text.contains("${"))
        {
            return Err(format!(
                "{reference}: unsupported whitespace or substitution in footprint text"
            ));
        }
    }
    Ok(())
}

pub(super) fn write(project: &Project<'_>, ids: &mut Ids) -> String {
    let board = &project.document.board;
    let edition = project.edition;
    let nets = BoardNets::new(project);
    let mut out = format!(
        "(kicad_pcb (version {}) (generator \"BREP\")\n",
        edition.pcb_revision()
    );
    let thickness = board.stackup.as_ref().map_or_else(
        || mm(SUBSTRATE_THICKNESS + 2 * (COPPER_THICKNESS + MASK_OVER_COPPER)),
        |stack| nm(stack.finished_nm()),
    );
    writeln!(out, "  (general (thickness {thickness})) (paper \"A4\")").unwrap();
    out.push_str("  (layers\n");
    if edition == Edition::Nine && board.layer_count == 2 && board.kept.drawings.is_empty() {
        let front = copper_type(board, 0);
        let back = copper_type(board, 1);
        writeln!(out, "    (0 \"F.Cu\" {front}) (31 \"B.Cu\" {back})").unwrap();
        out.push_str(concat!(
            "    (35 \"F.Paste\" user) (34 \"B.Paste\" user)\n",
            "    (37 \"F.SilkS\" user) (36 \"B.SilkS\" user)\n",
            "    (39 \"F.Mask\" user) (38 \"B.Mask\" user)\n",
            "    (44 \"Edge.Cuts\" user)\n",
            "    (47 \"F.CrtYd\" user) (46 \"B.CrtYd\" user)\n",
            "    (49 \"F.Fab\" user) (48 \"B.Fab\" user)\n",
            "  )\n"
        ));
    } else {
        write_layers(&mut out, board);
    }
    write_stack(&mut out, board, edition);
    nets.write_table(&mut out);
    for part in &project.parts {
        let component = part.component;
        let placement = part.placement;
        let definition = &project.definitions[part.definition];
        let rotation = angle(placement.rotation);
        let output = FootprintOutput {
            frame: FootprintFrame {
                board_angle: f64::from(rotation),
                bottom: placement.bottom,
            },
            reverse_template: false,
            fitting: component.fitting,
        };
        let layer = if placement.bottom { "B.Cu" } else { "F.Cu" };
        let at = xy(placement.at);
        let id = ids.next();
        writeln!(
            out,
            "  (footprint {}{} (layer \"{layer}\") (uuid \"{id}\") (at {at} {rotation})",
            quoted(&definition.library_id()),
            if board.kept.locked_parts.contains(&component.id) { " (locked yes)" } else { "" }
        )
        .unwrap();
        let (path, sheet_name, file) = match part.child {
            Some((sheet, symbol)) => (
                format!("/{}/{symbol}", sheet.id),
                format!("/{}/", sheet.name),
                project.child_file(),
            ),
            _ => (
                format!("/{}", component.id),
                "/".into(),
                format!("{}.kicad_sch", project.stem),
            ),
        };
        writeln!(
            out,
            "    (path {}) (sheetname {}) (sheetfile {})",
            quoted(&path),
            quoted(&sheet_name),
            quoted(&file)
        )
        .unwrap();
        if edition == Edition::Ten {
            out.push_str("    (units");
            let count = component.symbol.gate_count();
            for unit in 1..=count.max(1) {
                write!(out, " (unit (name {}) (pins", quoted(&crate::gate_letter(unit))).unwrap();
                let gate = if count == 0 { 0 } else { unit };
                for pin in component.symbol.pins.iter().filter(|pin| pin.gate == gate) {
                    write!(out, " {}", quoted(&pin.number)).unwrap();
                }
                out.push_str("))");
            }
            out.push_str(")\n");
        }
        footprint_body(
            &mut out,
            definition,
            (&component.reference, Some(placement.reference_text())),
            (&component.value, placement.value_text),
            &placement.fields,
            output,
            &part.nets,
            &nets,
            true,
        );
        out += "  )\n";
    }
    for ring in board.profile_rings() {
        outline(&mut out, ring, ids);
    }
    for drawing in &board.kept.drawings {
        writeln!(out, "  {}", drawing.source).unwrap();
    }
    for (track, net) in board.tracks.iter().zip(&project.track_nets) {
        write_track(&mut out, track, nets.net(net), board.layer_count, ids);
    }
    for (via, net) in board.vias.iter().zip(&project.via_nets) {
        write!(
            out,
            "  (via (at {}) (size {}) (drill {}) (layers \"F.Cu\" \"B.Cu\"){} (uuid \"{}\")",
            xy(via.at),
            mm(via.diameter),
            mm(via.drill),
            nets.net(net).field(),
            ids.next()
        )
        .unwrap();
        if edition == Edition::Ten {
            write_via_protection(&mut out, via.protection);
        }
        out += ")\n";
    }
    let mut layer_nets = BTreeMap::new();
    let mut competing = BTreeSet::new();
    for zone in &board.zones {
        if layer_nets.insert(zone.layer, &zone.net).is_some_and(|net| net != &zone.net) {
            competing.insert(zone.layer);
        }
    }
    for (index, zone) in board.zones.iter().enumerate() {
        let explicit = board.explicit_zone_priorities(zone.layer);
        let id = if explicit { zone.id } else { ids.next() };
        let priority = if explicit {
            Some(zone.priority.unwrap_or(0))
        } else if competing.contains(&zone.layer) {
            // Native boards use drawing order. Encode that order on this layer.
            Some((board.zones.len() - 1 - index) as u32)
        } else {
            None
        };
        writeln!(
            out,
            "  (zone {} (layer \"{}\") (uuid \"{}\") (hatch edge 0.5)",
            nets.net(&zone.net).zone_fields(),
            layer_name(zone.layer, board.layer_count),
            id
        )
        .unwrap();
        if let Some(priority) = priority {
            writeln!(out, "    (priority {priority})").unwrap();
        }
        // The connection the zone was given: a zone made here is filled with
        // thermal reliefs on through-hole pads only, which KiCad calls
        // `thru_hole_only`, so KiCad refills the same copper.
        let mode = match zone.pad_connection {
            crate::board::zones::PadConnection::ThroughHole => " thru_hole_only",
            crate::board::zones::PadConnection::Every => "",
            crate::board::zones::PadConnection::Solid => " yes",
        };
        writeln!(
            out,
            "    (connect_pads{mode} (clearance {})) (min_thickness {})",
            mm(zone.clearance.unwrap_or_else(|| board.rules.min_clearance())),
            mm(zone.min_width)
        )
        .unwrap();
        writeln!(
            out,
            "    (fill yes (thermal_gap {}) (thermal_bridge_width {}))",
            mm(zone.thermal_gap),
            mm(zone.spoke_width)
        )
        .unwrap();
        out += "    (polygon (pts";
        for &point in &zone.outline {
            write!(out, " (xy {})", xy(point)).unwrap();
        }
        out += "))\n  )\n";
    }
    for area in &board.rule_areas {
        let net = match edition {
            Edition::Nine => "(net 0) (net_name \"\")",
            Edition::Ten => "(net \"\")",
        };
        write!(out, "  (zone {net} (uuid \"{}\") (name {})", area.id, quoted(&area.name)).unwrap();
        if area.layers.len() == 1 {
            write!(out, " (layer {})", quoted(&layer_name(area.layers[0], board.layer_count))).unwrap();
        } else {
            out += " (layers";
            for &layer in &area.layers {
                write!(out, " {}", quoted(&layer_name(layer, board.layer_count))).unwrap();
            }
            out += ")";
        }
        out += " (hatch edge 0.5)\n    (keepout";
        let flags = &area.restrictions;
        for (name, blocked) in [
            ("tracks", flags.tracks), ("vias", flags.vias), ("pads", flags.pads),
            ("copperpour", flags.copperpour), ("footprints", flags.footprints),
        ] {
            let value = if blocked { "not_allowed" } else { "allowed" };
            write!(out, " ({name} {value})").unwrap();
        }
        out += ")\n";
        if let Some(fields) = &area.disabled_placement {
            let enabled = if board.kept.placement_areas.contains(&area.id) { "yes" } else { "no" };
            write!(out, "    (placement (enabled {enabled})").unwrap();
            for (key, value) in fields {
                write!(out, " ({key} {})", quoted(value)).unwrap();
            }
            out += ")\n";
        }
        out += "    (polygon (pts";
        for &point in &area.outline {
            write!(out, " (xy {})", xy(point)).unwrap();
        }
        out += "))\n  )\n";
    }
    out += ")\n";
    out
}

fn copper_type(board: &Board, layer: u8) -> &'static str {
    match board.stackup_settings.copper_type(layer) {
        CopperLayerType::Signal => "signal",
        CopperLayerType::Power => "power",
        CopperLayerType::Mixed => "mixed",
        CopperLayerType::Jumper => "jumper",
    }
}

fn write_layers(out: &mut String, board: &Board) {
    // KiCad 9 and 10 number copper F.Cu 0, B.Cu 2 and In{k}.Cu 2k+2, and
    // list it in stack order.
    let back = board.layer_count - 1;
    write!(out, "    (0 \"F.Cu\" {})", copper_type(board, 0)).unwrap();
    for inner in 1..back {
        write!(out, " ({} \"In{inner}.Cu\" {})", 2 * u32::from(inner) + 2, copper_type(board, inner)).unwrap();
    }
    writeln!(out, " (2 \"B.Cu\" {})", copper_type(board, back)).unwrap();
    out.push_str(concat!(
        "    (13 \"F.Paste\" user) (15 \"B.Paste\" user)\n",
        "    (5 \"F.SilkS\" user) (7 \"B.SilkS\" user)\n",
        "    (1 \"F.Mask\" user) (3 \"B.Mask\" user)\n",
        "    (25 \"Edge.Cuts\" user)\n",
        "    (31 \"F.CrtYd\" user) (29 \"B.CrtYd\" user)\n",
        "    (35 \"F.Fab\" user) (33 \"B.Fab\" user)\n",
    ));
    let used: BTreeSet<&str> = board.kept.drawings.iter().map(|drawing| drawing.layer.as_str()).collect();
    for layer in used {
        let number = match layer {
            "Dwgs.User" => 17,
            "Cmts.User" => 19,
            "Eco1.User" => 21,
            "Eco2.User" => 23,
            // `User.1` is 39, and each after it two more.
            _ => 37 + 2 * layer.trim_start_matches("User.").parse::<u32>().unwrap_or(1),
        };
        writeln!(out, "    ({number} \"{layer}\" user)").unwrap();
    }
    out.push_str("  )\n");
}

pub(super) fn library_footprint(definition: &Definition<'_>, edition: Edition) -> String {
    let mut out = format!(
        "(footprint {} (version {}) (generator \"BREP\") (layer \"F.Cu\")\n",
        quoted(&definition.name),
        edition.pcb_revision()
    );
    let value = definition
        .component
        .symbol
        .properties
        .get("Value")
        .unwrap_or(&definition.name);
    footprint_body(
        &mut out,
        definition,
        ("REF**", None),
        (value, None),
        &[],
        FootprintOutput {
            frame: FootprintFrame::default(),
            // KiCad checks the library copy after a top-to-bottom flip.
            // Reversing the template's positions matches the native
            // left-to-right reflection of a bottom placement.
            reverse_template: definition.for_bottom,
            fitting: crate::Fitting::default(),
        },
        &BTreeMap::new(),
        &BoardNets::default(),
        false,
    );
    out += ")\n";
    out
}

fn footprint_body(
    out: &mut String,
    definition: &Definition<'_>,
    // The reference and the value, and on the board where each one's text
    // is printed; a value with none is written hidden, as BREP keeps it.
    (reference, text): (&str, Option<FieldText>),
    (value, value_text): (&str, Option<FieldText>),
    // The placed part's other fields; a library copy has none.
    fields: &[PlacedField],
    output: FootprintOutput,
    nets: &BTreeMap<&str, String>,
    board_nets: &BoardNets<'_>,
    // On the board, where a paste opening keeps the net KiCad gave it; a
    // library copy has no nets.
    placed: bool,
) {
    let footprint = definition.footprint;
    match text {
        Some(text) => field_property(out, "Reference", reference, text, output.frame),
        None => property(out, "Reference", reference, -2, output),
    }
    match value_text {
        Some(text) => field_property(out, "Value", value, text, output.frame),
        None => property(out, "Value", value, 2, output),
    }
    for field in fields {
        field_property(out, &field.name, &field.value, field.look, output.frame);
    }
    let attribute = if footprint.pads.iter().any(|pad| pad.drill.is_some()) {
        "through_hole"
    } else {
        "smd"
    };
    // In the order KiCad writes them.
    let fitting = output.fitting;
    let flags: String = [
        (fitting.exclude_from_position_files, " exclude_from_pos_files"),
        (fitting.exclude_from_bom, " exclude_from_bom"),
        (fitting.do_not_populate, " dnp"),
    ]
    .iter()
    .filter(|(on, _)| *on)
    .map(|(_, flag)| *flag)
    .collect();
    writeln!(out, "    (attr {attribute}{flags})").unwrap();
    if !footprint.net_ties.is_empty() {
        let groups: String = footprint.net_ties.iter().map(|g| format!(" {}", quoted(&g.join(", ")))).collect();
        writeln!(out, "    (net_tie_pad_groups{groups})").unwrap();
    }
    for pad in &footprint.pads {
        write_pad(
            out,
            pad,
            output,
            board_nets.net(nets.get(pad.number.as_str()).map_or("", String::as_str)),
            false,
        );
    }
    for aperture in &footprint.apertures {
        let net = if placed { aperture.net.as_str() } else { "" };
        write_pad(out, &aperture.pad, output, board_nets.net(net), true);
    }
    for points in &footprint.silk {
        write_graphic(
            out,
            &LayerGraphic::new(
                GraphicLayer::FrontSilk,
                GraphicShape::Polyline {
                    points: points.clone(),
                },
            ),
            output,
        );
    }
    for graphic in &footprint.graphics {
        write_graphic(out, graphic, output);
    }
    for text in &footprint.texts {
        printed_text(out, "fp_text user", &text.text, text.look, output);
    }
    // The files the footprint keeps inside the board file, written back as
    // they were read: KiCad's own compressed data and checksum.
    if !footprint.embedded.is_empty() {
        out.push_str("    (embedded_files\n");
        for file in &footprint.embedded {
            let data = definition
                .embedded
                .binary_search_by(|d| d.checksum.cmp(&file.checksum))
                .map_or("", |n| definition.embedded[n].data.as_str());
            write!(out, "      (file\n        (name {})\n        (type {})\n        (data |", quoted(&file.name), file.kind).unwrap();
            let lines: Vec<&str> = data.as_bytes().chunks(76).map(|line| std::str::from_utf8(line).unwrap()).collect();
            out.push_str(&lines.join("\n          "));
            writeln!(out, "|)\n        (checksum {})\n      )", quoted(&file.checksum)).unwrap();
        }
        out.push_str("    )\n");
    }
    // The 3D model as the footprint names it, in the footprint's own frame:
    // the library copy and the placed one alike, as KiCad compares them.
    if let Some(model) = &footprint.model {
        let xyz = |v: [f64; 3]| format!("(xyz {} {} {})", v[0], v[1], v[2]);
        writeln!(
            out,
            "    (model {}\n      (offset {})\n      (scale {})\n      (rotate {})\n    )",
            quoted(&model.path),
            xyz(model.offset),
            xyz(model.scale),
            xyz(model.rotation)
        )
        .unwrap();
    }
}

/// A placed part's field `name`, Reference or Value, saying `value`, where
/// its text is printed, as KiCad writes it: the point in the placed,
/// unturned footprint's frame, the angle on the board.
fn field_property(out: &mut String, name: &str, value: &str, text: FieldText, frame: FootprintFrame) {
    let output = FootprintOutput { frame, reverse_template: false, fitting: crate::Fitting::default() };
    printed_text(out, &format!("property {}", quoted(name)), value, text, output);
}

/// A footprint text, `head` (`property "MPN"`, `fp_text user`) saying
/// `value`, where and how it is printed, as KiCad writes it.
fn printed_text(out: &mut String, head: &str, value: &str, text: FieldText, output: FootprintOutput) {
    let frame = output.frame;
    let angle = if frame.bottom { -text.angle } else { text.angle };
    let angle = (angle + frame.board_angle as i32).rem_euclid(360);
    let layer = frame.graphic_layer(text.layer);
    let unlocked = if text.unlocked { " (unlocked yes)" } else { "" };
    let hide = if text.hidden { " (hide yes)" } else { "" };
    // KiCad's order: along the line, across it, then mirror.
    let words: Vec<&str> = [
        match text.justify {
            Justify::Left => Some("left"),
            Justify::Centre => None,
            Justify::Right => Some("right"),
        },
        match text.vertical {
            Vertical::Top => Some("top"),
            Vertical::Centre => None,
            Vertical::Bottom => Some("bottom"),
        },
        (text.mirrored != frame.bottom).then_some("mirror"),
    ]
    .into_iter()
    .flatten()
    .collect();
    let justify = if words.is_empty() { String::new() } else { format!(" (justify {})", words.join(" ")) };
    let height = mm(text.height);
    writeln!(
        out,
        "    ({head} {} (at {} {angle}){unlocked} (layer \"{}\"){hide} (effects (font (size {height} {height}) (thickness {})){justify}))",
        quoted(value),
        xy(output.point(text.at)),
        layer.name(),
        mm(text.width),
    )
    .unwrap();
}

fn property(out: &mut String, name: &str, value: &str, y: i32, output: FootprintOutput) {
    let y = output.point(Point::new(0, y)).y;
    let (layer, justify) = if output.frame.bottom {
        ("B.Fab", " (justify mirror)")
    } else {
        ("F.Fab", "")
    };
    writeln!(out, "    (property \"{name}\" {} (at 0 {y} 0) (layer \"{layer}\") (hide yes) (effects (font (size 1 1) (thickness 0.15)){justify}))", quoted(value)).unwrap();
}

/// One pad, or with `opening` a paste opening with no copper: a pad on its
/// side's paste layer alone.
fn write_pad(out: &mut String, pad: &Pad, output: FootprintOutput, net: Net<'_>, opening: bool) {
    let shape = match pad.shape {
        PadShape::Rect => "rect",
        PadShape::Circle => "circle",
        PadShape::Oval => "oval",
        PadShape::RoundRect => "roundrect",
        PadShape::Trapezoid => "trapezoid",
        PadShape::Custom => unreachable!("preflight rejects custom pads"),
    };
    let kind = match (pad.drill, pad.plated) {
        (Some(_), true) => "thru_hole",
        (Some(_), false) => "np_thru_hole",
        (None, _) => "smd",
    };
    let frame = output.frame;
    let rotation = frame.board_angle;
    write!(
        out,
        "    (pad {} {kind} {shape} (at {} {rotation}) (size {})",
        quoted(&pad.number),
        xy(output.point(pad.at)),
        xy(pad.size)
    )
    .unwrap();
    if let Some(drill) = pad.drill {
        if let Some(height) = pad.drill_height {
            write!(out, " (drill oval {} {})", mm(drill), mm(height)).unwrap();
        } else {
            write!(out, " (drill {})", mm(drill)).unwrap();
        }
    }
    if pad.shape == PadShape::RoundRect {
        let ratio =
            f64::from(pad.effective_corner_radius()) / f64::from(pad.size.x.min(pad.size.y));
        write!(out, " (roundrect_rratio {ratio:.8})").unwrap();
    }
    if pad.shape == PadShape::Trapezoid {
        write!(
            out,
            " (rect_delta {})",
            xy(output.point(pad.trapezoid_delta))
        )
        .unwrap();
    }
    let mut layers = pad.layers;
    if frame.bottom {
        std::mem::swap(&mut layers.cover_front, &mut layers.cover_back);
    }
    let mut names = Vec::new();
    if opening {
        names.push(if pad.back != frame.bottom { "B.Paste" } else { "F.Paste" });
    } else if pad.drill.is_some() {
        names.push("*.Cu");
        if !layers.cover_front {
            names.push("F.Mask");
        }
        if !layers.cover_back {
            names.push("B.Mask");
        }
    } else if pad.back != frame.bottom {
        names.push("B.Cu");
        if !layers.cover_back {
            names.push("B.Mask");
        }
        if !layers.no_paste {
            names.push("B.Paste");
        }
    } else {
        names.push("F.Cu");
        if !layers.cover_front {
            names.push("F.Mask");
        }
        if !layers.no_paste {
            names.push("F.Paste");
        }
    }
    out.push_str(" (layers");
    for name in names {
        write!(out, " \"{name}\"").unwrap();
    }
    out.push(')');
    if let Some(margin) = layers.mask_margin {
        write!(out, " (solder_mask_margin {})", mm(margin)).unwrap();
    }
    if let Some(margin) = layers.paste_margin {
        write!(out, " (solder_paste_margin {})", mm(margin)).unwrap();
    }
    if let Some(connection) = pad.zone_connection {
        write!(out, " (zone_connect {})", connection.kicad()).unwrap();
    }
    writeln!(out, "{})", net.pad_field()).unwrap();
}

fn write_graphic(out: &mut String, graphic: &LayerGraphic, output: FootprintOutput) {
    let frame = output.frame;
    let physical_layer = frame.graphic_layer(graphic.layer);
    let layer = physical_layer.name();
    let point = |p| xy(output.point(p));
    let width = mm(graphic.width());
    let pen = format!("(stroke (width {width}) (type default))");
    let fill = if graphic.filled { "yes" } else { "no" };
    // Copper with its mask open is on both layers, the opening's own margin after them.
    let on = match graphic.mask {
        None => format!("(layer \"{layer}\")"),
        Some(mask) => {
            let opened = if physical_layer.front() { "F.Mask" } else { "B.Mask" };
            let margin = mask.margin.map_or(String::new(), |m| format!(" (solder_mask_margin {})", mm(m)));
            format!("(layers \"{layer}\" \"{opened}\"){margin}")
        }
    };
    match &graphic.shape {
        GraphicShape::Polyline { points } if graphic.closed() => {
            out.push_str("    (fp_poly (pts");
            for &p in &points[..points.len() - 1] {
                write!(out, " (xy {})", point(p)).unwrap();
            }
            writeln!(out, ") {pen} (fill {fill}) {on})").unwrap();
        }
        GraphicShape::Polyline { points } => {
            for pair in points.windows(2) {
                writeln!(
                    out,
                    "    (fp_line (start {}) (end {}) {pen} {on})",
                    point(pair[0]),
                    point(pair[1])
                )
                .unwrap();
            }
        }
        GraphicShape::Arc { start, mid, end } => {
            writeln!(
                out,
                "    (fp_arc (start {}) (mid {}) (end {}) {pen} {on})",
                point(*start),
                point(*mid),
                point(*end)
            )
            .unwrap();
        }
        GraphicShape::Circle { center, radius } => {
            let end = center.offset(Point::new(*radius, 0));
            writeln!(
                out,
                "    (fp_circle (center {}) (end {}) {pen} (fill {fill}) {on})",
                point(*center),
                point(end)
            )
            .unwrap();
        }
        GraphicShape::Text {
            at,
            text,
            height,
            angle,
        } => {
            let angle = if frame.bottom { -*angle } else { *angle };
            let angle = (angle + frame.board_angle as i32).rem_euclid(360);
            let height = mm(*height);
            let justify = if frame.bottom && !physical_layer.front() {
                " (justify mirror)"
            } else {
                ""
            };
            writeln!(out, "    (fp_text user {} (at {} {angle}) (layer \"{layer}\") (effects (font (size {height} {height}) (thickness {width})){justify}))",
                quoted(text), point(*at)).unwrap();
        }
    }
}

fn write_stack(out: &mut String, board: &Board, edition: Edition) {
    let rules = &board.rules;
    writeln!(
        out,
        "  (setup (pad_to_mask_clearance {})",
        mm(rules.mask_expansion)
    )
    .unwrap();
    let tenting = match (rules.tent_vias, edition) {
        (true, _) => " front back",
        (false, Edition::Nine) => " none",
        (false, Edition::Ten) => "",
    };
    write!(out, "    (tenting{tenting})").unwrap();
    if edition == Edition::Ten {
        write_via_protection(out, rules.via_protection);
    }
    for (name, at) in &board.kept.origins {
        write!(out, "\n    ({name} {at})").unwrap();
    }
    out.push_str("\n    (stackup\n");
    let colours = &board.kept.colours;
    // KiCad lists the silkscreen in the stack only for its colour here.
    let legend = |out: &mut String, layer: &str, kind: &str| {
        if colours.contains_key(layer) {
            writeln!(out, "      (layer \"{layer}\" (type \"{kind}\"){})", colour(colours, layer)).unwrap();
        }
    };
    legend(out, "F.SilkS", "Top Silk Screen");
    if let Some(stack) = &board.stackup {
        write_physical_stack(out, stack, colours);
    } else {
        write_implicit_stack(out, colours);
    }
    legend(out, "B.SilkS", "Bottom Silk Screen");
    write_stack_settings(out, &board.stackup_settings);
    out.push_str("    )\n  )\n");
}

fn write_stack_settings(out: &mut String, settings: &Settings) {
    if let Some(finish) = &settings.copper_finish {
        writeln!(out, "      (copper_finish {})", quoted(finish)).unwrap();
    }
    for (name, enabled) in [
        ("dielectric_constraints", settings.dielectric_constraints),
        ("edge_plating", settings.edge_plating),
        ("castellated_pads", settings.castellated_pads),
    ] {
        if enabled {
            writeln!(out, "      ({name} yes)").unwrap();
        }
    }
    let edge_connector = match settings.edge_connector {
        EdgeConnector::None => return,
        EdgeConnector::Yes => "yes",
        EdgeConnector::Bevelled => "bevelled",
    };
    writeln!(out, "      (edge_connector {edge_connector})").unwrap();
}

fn write_via_protection(out: &mut String, protection: crate::board::ViaProtection) {
    for (name, value) in [("capping", protection.capping), ("filling", protection.filling)] {
        if let Some(value) = value {
            let value = if value { "yes" } else { "no" };
            write!(out, " ({name} {value})").unwrap();
        }
    }
}

/// The colour kept for stackup layer `layer`, as KiCad writes it.
fn colour(colours: &BTreeMap<String, String>, layer: &str) -> String {
    colours.get(layer).map_or_else(String::new, |colour| format!(" (color {})", quoted(colour)))
}

fn write_physical_stack(out: &mut String, stack: &Stackup, colours: &BTreeMap<String, String>) {
    let layers = stack.layers();
    let count = stack.layer_count();
    writeln!(
        out,
        "      (layer \"F.Mask\" (type \"Top Solder Mask\"){} (thickness {}))",
        colour(colours, "F.Mask"),
        nm(layers.mask_nm[0])
    )
    .unwrap();
    for (index, &foil) in layers.copper_nm.iter().enumerate() {
        if let Some(gap) = index.checked_sub(1) {
            let dielectric = &layers.dielectric[gap];
            let kind = match dielectric.kind {
                DielectricKind::Core => "core",
                DielectricKind::Prepreg => "prepreg",
            };
            writeln!(
                out,
                "      (layer \"dielectric {index}\" (type \"{kind}\"){} (thickness {}) (material {}) (epsilon_r {}) (loss_tangent {}))",
                colour(colours, &format!("dielectric {index}")),
                nm(dielectric.thickness_nm),
                quoted(dielectric.material.as_ref().unwrap()),
                dielectric.epsilon_r.unwrap(),
                dielectric.loss_tangent.unwrap()
            )
            .unwrap();
        }
        writeln!(
            out,
            "      (layer \"{}\" (type \"copper\") (thickness {}))",
            layer_name(index as u8, count),
            nm(foil)
        )
        .unwrap();
    }
    writeln!(
        out,
        "      (layer \"B.Mask\" (type \"Bottom Solder Mask\"){} (thickness {}))",
        colour(colours, "B.Mask"),
        nm(layers.mask_nm[1])
    )
    .unwrap();
}

fn nm(value: u64) -> String {
    format!("{}.{:06}", value / 1_000_000, value % 1_000_000)
}

fn write_implicit_stack(out: &mut String, colours: &BTreeMap<String, String>) {
    writeln!(
        out,
        "      (layer \"F.Mask\" (type \"Top Solder Mask\"){} (thickness {}))",
        colour(colours, "F.Mask"),
        mm(MASK_OVER_COPPER)
    )
    .unwrap();
    writeln!(
        out,
        "      (layer \"F.Cu\" (type \"copper\") (thickness {}))",
        mm(COPPER_THICKNESS)
    )
    .unwrap();
    writeln!(out, "      (layer \"dielectric 1\" (type \"core\"){} (thickness {}) (material \"FR4\") (epsilon_r 4.5) (loss_tangent 0.02))", colour(colours, "dielectric 1"), mm(SUBSTRATE_THICKNESS)).unwrap();
    writeln!(
        out,
        "      (layer \"B.Cu\" (type \"copper\") (thickness {}))",
        mm(COPPER_THICKNESS)
    )
    .unwrap();
    writeln!(
        out,
        "      (layer \"B.Mask\" (type \"Bottom Solder Mask\"){} (thickness {}))",
        colour(colours, "B.Mask"),
        mm(MASK_OVER_COPPER)
    )
    .unwrap();
}

fn outline(out: &mut String, ring: &ProfileRing, ids: &mut Ids) {
    match ring {
        ProfileRing::Polygon(points) => {
            for (&start, &end) in points.iter().zip(points.iter().cycle().skip(1)) {
                write_edge(out, "line", &xy(start), None, &xy(end), ids);
            }
        }
        ProfileRing::Curved(ring) => {
            for &edge in ring.edges() {
                let [start, end] = edge.endpoints().map(profile_xy);
                match edge {
                    ProfileEdge::Line { .. } => write_edge(out, "line", &start, None, &end, ids),
                    ProfileEdge::Arc { through, .. } => {
                        write_edge(out, "arc", &start, Some(&profile_xy(through)), &end, ids);
                    }
                }
            }
        }
    }
}

fn write_edge(
    out: &mut String,
    kind: &str,
    start: &str,
    mid: Option<&str>,
    end: &str,
    ids: &mut Ids,
) {
    write!(out, "  (gr_{kind} (start {start})").unwrap();
    if let Some(mid) = mid {
        write!(out, " (mid {mid})").unwrap();
    }
    writeln!(
        out,
        " (end {end}) (stroke (width 0.05) (type default)) (layer \"Edge.Cuts\") (uuid \"{}\"))",
        ids.next()
    )
    .unwrap();
}

fn profile_xy(p: ProfilePoint) -> String {
    let coordinate = |value: i64| {
        let sign = if value < 0 { "-" } else { "" };
        format!("{sign}{}", nm(value.unsigned_abs()))
    };
    format!("{} {}", coordinate(p.x), coordinate(p.y))
}

fn write_track(out: &mut String, track: &Track, net: Net<'_>, layer_count: u8, ids: &mut Ids) {
    let width = mm(track.width);
    let layer = layer_name(track.layer, layer_count);
    for pair in track.points.windows(2) {
        writeln!(
            out,
            "  (segment (start {}) (end {}) (width {width}) (layer \"{layer}\"){} (uuid \"{}\"))",
            xy(pair[0]),
            xy(pair[1]),
            net.field(),
            ids.next()
        )
        .unwrap();
    }
}
