use super::{Definition, Edition, Ids, Project, angle, mm, profile, quoted, xy};
use crate::board::profile::{ProfileEdge, ProfilePoint, ProfileRing};
use crate::board::stackup::{DielectricKind, Stackup};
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
    let mut pour_nets = BTreeMap::new();
    for zone in &board.zones {
        if pour_nets
            .insert(zone.layer, &zone.net)
            .is_some_and(|old| old != &zone.net)
        {
            return Err(format!(
                "KiCad export needs priority support for different-net zones on {}",
                layer_name(zone.layer, board.layer_count)
            ));
        }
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
    if footprint.model.is_some() || footprint.courtyard_margin.is_some() {
        return Err(format!(
            "{reference}: KiCad export of external footprint models or custom courtyard margins is outside this slice"
        ));
    }
    let pins: BTreeSet<_> = component
        .symbol
        .pins
        .iter()
        .map(|pin| &pin.number)
        .collect();
    let pads: BTreeSet<_> = footprint.pads.iter().map(|pad| &pad.number).collect();
    if pads != pins || pads.len() != footprint.pads.len() {
        return Err(format!(
            "{reference}: KiCad export needs one numbered pad per symbol pin"
        ));
    }
    for pad in &footprint.pads {
        if !pad.plated
            || pad.vias.is_some()
            || pad.layers.paste_windows.is_some()
            || pad.shape == PadShape::Custom
        {
            return Err(format!(
                "{reference} pad {}: KiCad export of the padstack, custom copper or paste windows is outside this slice",
                pad.number
            ));
        }
        if pad.shape == PadShape::Circle && pad.size.x != pad.size.y
            || pad.shape == PadShape::RoundRect && pad.effective_corner_radius() <= 0
        {
            return Err(format!(
                "{reference} pad {}: the pad shape cannot be reproduced in KiCad",
                pad.number
            ));
        }
        if pad.layers.mask_margin == Some(0) {
            return Err(format!(
                "{reference} pad {}: KiCad cannot retain a zero mask expansion override",
                pad.number
            ));
        }
    }
    if footprint.silk.is_empty()
        && !footprint
            .graphics
            .iter()
            .any(|item| item.layer == GraphicLayer::FrontSilk)
        && footprint.graphics.iter().any(|item| {
            item.layer == GraphicLayer::FrontFab && !matches!(item.shape, GraphicShape::Text { .. })
        })
    {
        return Err(format!(
            "{reference}: a fabrication-only outline cannot re-import on its original layer"
        ));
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
    if edition == Edition::Nine && board.layer_count == 2 {
        out.push_str(concat!(
            "    (0 \"F.Cu\" signal) (31 \"B.Cu\" signal)\n",
            "    (35 \"F.Paste\" user) (34 \"B.Paste\" user)\n",
            "    (37 \"F.SilkS\" user) (36 \"B.SilkS\" user)\n",
            "    (39 \"F.Mask\" user) (38 \"B.Mask\" user)\n",
            "    (44 \"Edge.Cuts\" user)\n",
            "    (47 \"F.CrtYd\" user) (46 \"B.CrtYd\" user)\n",
            "    (49 \"F.Fab\" user) (48 \"B.Fab\" user)\n",
            "  )\n"
        ));
    } else {
        write_layers(&mut out, board.layer_count);
    }
    write_stack(&mut out, &board.rules, board.stackup.as_ref(), edition);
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
        };
        let layer = if placement.bottom { "B.Cu" } else { "F.Cu" };
        let at = xy(placement.at);
        let id = ids.next();
        writeln!(
            out,
            "  (footprint {} (layer \"{layer}\") (uuid \"{id}\") (at {at} {rotation})",
            quoted(&definition.library_id())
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
            out.push_str("    (units (unit (name \"A\") (pins");
            for pin in &component.symbol.pins {
                write!(out, " {}", quoted(&pin.number)).unwrap();
            }
            out.push_str(")))\n");
        }
        footprint_body(
            &mut out,
            definition,
            &component.reference,
            &component.value,
            output,
            &part.nets,
            &nets,
        );
        out += "  )\n";
    }
    for ring in board.profile_rings() {
        outline(&mut out, ring, ids);
    }
    for (track, net) in board.tracks.iter().zip(&project.track_nets) {
        write_track(&mut out, track, nets.net(net), board.layer_count, ids);
    }
    for (via, net) in board.vias.iter().zip(&project.via_nets) {
        writeln!(
            out,
            "  (via (at {}) (size {}) (drill {}) (layers \"F.Cu\" \"B.Cu\"){} (uuid \"{}\"))",
            xy(via.at),
            mm(via.diameter),
            mm(via.drill),
            nets.net(net).field(),
            ids.next()
        )
        .unwrap();
    }
    for zone in &board.zones {
        writeln!(
            out,
            "  (zone {} (layer \"{}\") (uuid \"{}\") (hatch edge 0.5)",
            nets.net(&zone.net).zone_fields(),
            layer_name(zone.layer, board.layer_count),
            ids.next()
        )
        .unwrap();
        writeln!(
            out,
            "    (connect_pads (clearance {})) (min_thickness {})",
            mm(board.rules.min_clearance()),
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
    out += ")\n";
    out
}

fn write_layers(out: &mut String, layer_count: u8) {
    // KiCad 9 and 10 number copper F.Cu 0, B.Cu 2 and In{k}.Cu 2k+2, and
    // list it in stack order.
    out.push_str("    (0 \"F.Cu\" signal)");
    for inner in 1..layer_count.saturating_sub(1) {
        write!(out, " ({} \"In{inner}.Cu\" signal)", 2 * u32::from(inner) + 2).unwrap();
    }
    out.push_str(" (2 \"B.Cu\" signal)\n");
    out.push_str(concat!(
        "    (13 \"F.Paste\" user) (15 \"B.Paste\" user)\n",
        "    (5 \"F.SilkS\" user) (7 \"B.SilkS\" user)\n",
        "    (1 \"F.Mask\" user) (3 \"B.Mask\" user)\n",
        "    (25 \"Edge.Cuts\" user)\n",
        "    (31 \"F.CrtYd\" user) (29 \"B.CrtYd\" user)\n",
        "    (35 \"F.Fab\" user) (33 \"B.Fab\" user)\n",
        "  )\n"
    ));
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
        "REF**",
        value,
        FootprintOutput {
            frame: FootprintFrame::default(),
            // KiCad checks the library copy after a top-to-bottom flip.
            // Reversing the template's positions matches the native
            // left-to-right reflection of a bottom placement.
            reverse_template: definition.for_bottom,
        },
        &BTreeMap::new(),
        &BoardNets::default(),
    );
    out += ")\n";
    out
}

fn footprint_body(
    out: &mut String,
    definition: &Definition<'_>,
    reference: &str,
    value: &str,
    output: FootprintOutput,
    nets: &BTreeMap<&str, String>,
    board_nets: &BoardNets<'_>,
) {
    let footprint = definition.footprint;
    property(out, "Reference", reference, -2, output);
    property(out, "Value", value, 2, output);
    let attribute = if footprint.pads.iter().any(|pad| pad.drill.is_some()) {
        "through_hole"
    } else {
        "smd"
    };
    writeln!(out, "    (attr {attribute})").unwrap();
    for pad in &footprint.pads {
        write_pad(
            out,
            pad,
            output,
            board_nets.net(nets.get(pad.number.as_str()).map_or("", String::as_str)),
        );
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

fn write_pad(out: &mut String, pad: &Pad, output: FootprintOutput, net: Net<'_>) {
    let shape = match pad.shape {
        PadShape::Rect => "rect",
        PadShape::Circle => "circle",
        PadShape::Oval => "oval",
        PadShape::RoundRect => "roundrect",
        PadShape::Trapezoid => "trapezoid",
        PadShape::Custom => unreachable!("preflight rejects custom pads"),
    };
    let kind = if pad.drill.is_some() {
        "thru_hole"
    } else {
        "smd"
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
    if pad.drill.is_some() {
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
    match &graphic.shape {
        GraphicShape::Polyline { points } if graphic.closed() => {
            out.push_str("    (fp_poly (pts");
            for &p in &points[..points.len() - 1] {
                write!(out, " (xy {})", point(p)).unwrap();
            }
            writeln!(out, ") {pen} (fill {fill}) (layer \"{layer}\"))").unwrap();
        }
        GraphicShape::Polyline { points } => {
            for pair in points.windows(2) {
                writeln!(
                    out,
                    "    (fp_line (start {}) (end {}) {pen} (layer \"{layer}\"))",
                    point(pair[0]),
                    point(pair[1])
                )
                .unwrap();
            }
        }
        GraphicShape::Arc { start, mid, end } => {
            writeln!(
                out,
                "    (fp_arc (start {}) (mid {}) (end {}) {pen} (layer \"{layer}\"))",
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
                "    (fp_circle (center {}) (end {}) {pen} (fill {fill}) (layer \"{layer}\"))",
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

fn write_stack(out: &mut String, rules: &DesignRules, stack: Option<&Stackup>, edition: Edition) {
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
    writeln!(out, "    (tenting{tenting})\n    (stackup").unwrap();
    if let Some(stack) = stack {
        write_physical_stack(out, stack);
    } else {
        write_implicit_stack(out);
    }
    out.push_str("    )\n  )\n");
}

fn write_physical_stack(out: &mut String, stack: &Stackup) {
    let layers = stack.layers();
    let count = stack.layer_count();
    writeln!(
        out,
        "      (layer \"F.Mask\" (type \"Top Solder Mask\") (thickness {}))",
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
                "      (layer \"dielectric {index}\" (type \"{kind}\") (thickness {}) (material {}) (epsilon_r {}) (loss_tangent {}))",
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
        "      (layer \"B.Mask\" (type \"Bottom Solder Mask\") (thickness {}))",
        nm(layers.mask_nm[1])
    )
    .unwrap();
}

fn nm(value: u64) -> String {
    format!("{}.{:06}", value / 1_000_000, value % 1_000_000)
}

fn write_implicit_stack(out: &mut String) {
    writeln!(
        out,
        "      (layer \"F.Mask\" (type \"Top Solder Mask\") (thickness {}))",
        mm(MASK_OVER_COPPER)
    )
    .unwrap();
    writeln!(
        out,
        "      (layer \"F.Cu\" (type \"copper\") (thickness {}))",
        mm(COPPER_THICKNESS)
    )
    .unwrap();
    writeln!(out, "      (layer \"dielectric 1\" (type \"core\") (thickness {}) (material \"FR4\") (epsilon_r 4.5) (loss_tangent 0.02))", mm(SUBSTRATE_THICKNESS)).unwrap();
    writeln!(
        out,
        "      (layer \"B.Cu\" (type \"copper\") (thickness {}))",
        mm(COPPER_THICKNESS)
    )
    .unwrap();
    writeln!(
        out,
        "      (layer \"B.Mask\" (type \"Bottom Solder Mask\") (thickness {}))",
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
