use super::{Definition, Ids, Project, Sheet, angle, mm, quoted, xy};
use crate::hierarchy::repeated::RepeatedHierarchy;
use crate::hierarchy::{Hierarchy, Port, PortShape};
use crate::kicad::project_net_classes::LABEL_PROPERTY;
use crate::note::{Colour, Horizontal, LineStyle, Note, Vertical};
use crate::{Component, Document, Graphic, Label, Point, Uuid, on_segment};
use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write;

const FONT: &str = "(font (size 1.27 1.27))";
const STROKE: &str = "(stroke (width 0) (type default))";

pub(super) fn check_part(part: &Component) -> Result<(), String> {
    let symbol = &part.symbol;
    let error = |capability| {
        Err(format!(
            "{} needs {capability} support for KiCad export",
            part.reference
        ))
    };
    if part.off_board
        || symbol.power_net.is_some()
        || part.reference.starts_with('#')
        || symbol.pins.is_empty()
    {
        return error("a physical, placed schematic part");
    }
    let gate_count = symbol.gate_count();
    if symbol.unit_count > 1 || symbol.pins.iter().any(|pin| pin.unit != 0) {
        return error("multiple electrical port groups");
    }
    if gate_count > 0 {
        if gate_count < 2
            || !part.gates.iter().map(|gate| gate.gate).eq(1..=gate_count)
            || (1..=gate_count).any(|gate| !symbol.pins.iter().any(|pin| pin.gate == gate))
            || symbol.pins.iter().any(|pin| pin.gate == 0)
            || (0..symbol.graphics.len()).any(|index| symbol.graphic_gate(index) == 0)
        {
            return error("a fully placed, pin-bearing symbol unit for every gate");
        }
    } else if !part.gates.is_empty() {
        return error("consistent schematic gates");
    }
    if !part.pin_functions.is_empty() || symbol.pins.iter().any(|pin| !pin.alternates.is_empty()) {
        return error("alternate pin functions");
    }
    if !part
        .reference
        .chars()
        .all(|c| c.is_ascii_alphanumeric() || c == '_')
        || !part
            .reference
            .starts_with(|c: char| c.is_ascii_alphabetic())
        || !part.reference.ends_with(|c: char| c.is_ascii_digit())
    {
        return error("an annotated reference designator");
    }
    if part.value.chars().any(char::is_control)
        || symbol.properties.iter().chain(&part.fields).any(|(key, value)| {
            key.chars().any(char::is_control) || value.chars().any(char::is_control)
        })
    {
        return error("control characters in symbol properties");
    }
    for pin in &symbol.pins {
        if pin.at.x != pin.end.x && pin.at.y != pin.end.y {
            return Err(format!(
                "{} pin {} needs a cardinal direction in KiCad",
                part.reference, pin.number
            ));
        }
        if !matches!(
            pin.electrical_type.as_str(),
            "input"
                | "output"
                | "bidirectional"
                | "tri_state"
                | "passive"
                | "free"
                | "unspecified"
                | "power_in"
                | "power_out"
                | "open_collector"
                | "open_emitter"
                | "no_connect"
        ) {
            return Err(format!(
                "{} pin {} uses unsupported electrical type '{}'",
                part.reference, pin.number, pin.electrical_type
            ));
        }
        if pin.name.is_empty()
            || pin.name.chars().any(char::is_control)
            || pin.number.chars().any(char::is_control)
        {
            return Err(format!(
                "{} pin {} has an unsupported name or number",
                part.reference, pin.number
            ));
        }
    }
    for graphic in &symbol.graphics {
        let valid = match graphic {
            Graphic::Path(points) => points.len() >= 2,
            Graphic::Circle { radius, .. } => *radius > 0,
            Graphic::Text {
                size, text, angle, ..
            } => *size > 0 && !text.chars().any(char::is_control) && [0, 90].contains(angle),
        };
        if !valid {
            return error("the symbol's drawing geometry or text");
        }
    }
    Ok(())
}

fn portable_name(name: &str) -> bool {
    !name.is_empty()
        && name.trim() == name
        && name
            .bytes()
            .all(|c| c.is_ascii_alphanumeric() || b" _-.+".contains(&c))
}

fn check_bus_name(name: &str, sheet: &str) -> Result<(), String> {
    if name.contains(['[', ']', '{', '}']) {
        return Err(format!(
            "KiCad export of bus label or port '{name}' on sheet '{sheet}' is outside this slice"
        ));
    }
    Ok(())
}

pub(super) fn check_hierarchy(document: &Document, hierarchy: &Hierarchy) -> Result<(), String> {
    let child = &hierarchy.child;
    check_labels("root", &document.labels)?;
    check_labels(&child.name, &child.labels)?;
    check_sheet(Sheet::from(child), &child.ports)
}

pub(super) fn check_repeated(
    document: &Document,
    repeated: &RepeatedHierarchy,
) -> Result<(), String> {
    let child = &repeated.child;
    if !child.no_connects.is_empty() || !child.power_flags.is_empty() {
        return Err("KiCad export of no-connect markers or power flags on a shared child sheet is outside this slice".into());
    }
    check_labels("root", &document.labels)?;
    check_labels("shared child", &child.labels)?;
    for instance in &repeated.instances {
        check_sheet(Sheet::from(instance), &child.ports)?;
    }
    Ok(())
}

fn check_labels(page: &str, labels: &[Label]) -> Result<(), String> {
    for label in labels {
        check_bus_name(&label.name, page)?;
        if !portable_name(&label.name) || label.flag {
            return Err(format!(
                "KiCad export cannot preserve label '{}' on sheet '{page}'",
                label.name
            ));
        }
    }
    Ok(())
}

fn check_sheet(child: Sheet<'_>, ports: &[Port]) -> Result<(), String> {
    if !portable_name(child.name) {
        return Err(format!(
            "KiCad export cannot preserve child sheet name '{}'",
            child.name
        ));
    }
    if child.page_number == "1"
        || child.page_number.is_empty()
        || !child.page_number.bytes().all(|c| c.is_ascii_digit())
    {
        return Err(format!(
            "KiCad export cannot preserve page number '{}' for child sheet '{}'",
            child.page_number, child.name,
        ));
    }
    let bounds = &child.symbol;
    let representable_point =
        |point: Point| point.x.checked_mul(1000).is_some() && point.y.checked_mul(1000).is_some();
    if !representable_point(bounds.min)
        || !representable_point(bounds.max)
        || !representable_point(Point::new(
            bounds.max.x - bounds.min.x,
            bounds.max.y - bounds.min.y,
        ))
    {
        return Err(format!(
            "KiCad export cannot preserve the bounds of child sheet '{}'",
            child.name
        ));
    }
    for pin in &bounds.pins {
        check_bus_name(&pin.name, child.name)?;
        let faces_out = match angle(pin.rotation) {
            0 => pin.at.x == bounds.max.x,
            90 => pin.at.y == bounds.min.y,
            180 => pin.at.x == bounds.min.x,
            _ => pin.at.y == bounds.max.y,
        };
        if !portable_name(&pin.name) || !faces_out {
            return Err(format!(
                "KiCad export cannot preserve sheet pin '{}' on '{}'",
                pin.name, child.name
            ));
        }
    }
    for port in ports {
        check_bus_name(&port.name, child.name)?;
        if !portable_name(&port.name) || !representable_point(port.at) {
            return Err(format!(
                "KiCad export cannot preserve hierarchical label '{}' on '{}'",
                port.name, child.name
            ));
        }
    }
    Ok(())
}

pub(super) fn write(project: &Project<'_>, root: Uuid, is_child: bool, ids: &mut Ids) -> String {
    let hierarchical = project.hierarchy.is_some() || project.repeated.is_some();
    let file_id = match (is_child, project.repeated) {
        (true, Some(repeated)) => repeated.child.id,
        (true, None) => ids.next(),
        (false, _) => root,
    };
    let parts = || {
        project.parts.iter().filter(|part| match part.child {
            None => !is_child,
            Some((sheet, _)) => {
                is_child
                    && project
                        .repeated
                        .is_none_or(|repeated| sheet.id == repeated.instances[0].id)
            }
        })
    };
    let mut out = format!(
        "(kicad_sch (version {}) (generator \"BREP\") (uuid \"{file_id}\") (paper \"A4\")\n",
        project.edition.schematic_revision()
    );
    out += "  (lib_symbols\n";
    if hierarchical {
        let used: BTreeSet<_> = parts().map(|part| part.definition).collect();
        for index in used {
            let definition = &project.definitions[index];
            write_definition(&mut out, definition, &definition.library_id());
        }
    } else {
        for definition in &project.definitions {
            write_definition(&mut out, definition, &definition.library_id());
        }
    }
    out += "  )\n";

    let schematic = project.document;
    let root_pins: Vec<_> = project
        .sheets()
        .flat_map(|sheet| sheet.symbol.pins.iter().map(|pin| pin.at))
        .collect();
    let (wires, labels, junctions, ports, globals) =
        match (is_child, project.hierarchy, project.repeated) {
            (true, Some(hierarchy), _) => {
                let child = &hierarchy.child;
                (
                    &child.wires,
                    &child.labels,
                    &child.junctions,
                    child.ports.as_slice(),
                    Some(&child.global_labels),
                )
            }
            (true, _, Some(repeated)) => {
                let child = &repeated.child;
                (
                    &child.wires,
                    &child.labels,
                    &child.junctions,
                    child.ports.as_slice(),
                    Some(&child.global_labels),
                )
            }
            _ => (
                &schematic.wires,
                &schematic.labels,
                &schematic.junctions,
                &[][..],
                project
                    .hierarchy
                    .map(|h| &h.root_global_labels)
                    .or_else(|| project.repeated.map(|h| &h.root_global_labels)),
            ),
        };
    let notes = match (is_child, project.hierarchy, project.repeated) {
        (true, Some(hierarchy), _) => &hierarchy.child.notes,
        (true, _, Some(repeated)) => &repeated.child.notes,
        _ => &schematic.notes,
    };
    let mut points = junctions.clone();
    points.extend(labels.iter().map(|label| label.at));
    points.extend(ports.iter().map(|port| port.at));
    if !is_child {
        points.extend(root_pins);
    }
    points.extend(wires.iter().flat_map(|wire| [wire.a, wire.b]));
    points.extend(
        parts()
            .map(|part| part.component)
            .flat_map(|part| part.symbol.pins.iter().map(|pin| part.pin_at(pin))),
    );
    let mut junctions = junctions.clone();
    let mut segments = BTreeSet::new();
    for wire in wires {
        for endpoints in wire.points().windows(2) {
            let (a, b) = (endpoints[0], endpoints[1]);
            let (start, end) = (a.min(b), a.max(b));
            let splits = points
                .range(start..=end)
                .filter(|&&p| on_segment(p, start, end));
            let mut previous = start;
            for &point in splits.chain(std::iter::once(&end)) {
                if point != previous {
                    segments.insert((previous, point));
                    previous = point;
                }
            }
        }
    }
    let mut degree = BTreeMap::new();
    for (a, b) in segments {
        *degree.entry(a).or_insert(0) += 1;
        *degree.entry(b).or_insert(0) += 1;
        writeln!(
            out,
            "  (wire (pts (xy {}) (xy {})) {STROKE} (uuid \"{}\"))",
            xy(a),
            xy(b),
            ids.next()
        )
        .unwrap();
    }
    junctions.extend(
        degree
            .into_iter()
            .filter_map(|(point, degree)| (degree >= 3).then_some(point)),
    );
    for junction in junctions {
        writeln!(
            out,
            "  (junction (at {}) (diameter 0) (color 0 0 0 0) (uuid \"{}\"))",
            xy(junction),
            ids.next()
        )
        .unwrap();
    }
    write_notes(&mut out, notes, ids);
    for label in labels {
        let rotation = angle(label.rotation);
        let at = xy(label.at);
        let id = ids.next();
        let local = match globals {
            Some(globals) => (!globals.contains(&label.id)).then_some(label.name.as_str()),
            None => label.name.strip_prefix('/'),
        };
        if let Some(local) = local {
            write!(out, "  (label {} (at {at} {rotation}) (effects {FONT} (justify left bottom)) (uuid \"{id}\")", quoted(local)).unwrap();
        } else {
            write!(out, "  (global_label {} (shape passive) (at {at} {rotation}) (effects {FONT} (justify left)) (uuid \"{id}\")", quoted(&label.name)).unwrap();
        }
        if let Some(class) = project.class_labels.get(&label.id) {
            out.push('\n');
            property(&mut out, LABEL_PROPERTY, class, label.at, true);
            out.push_str("  ");
        }
        out.push_str(")\n");
    }

    let mut shared_instances = Vec::new();
    let mut references = BTreeMap::new();
    if is_child && let Some(repeated) = project.repeated {
        shared_instances.extend(&repeated.instances);
        shared_instances.sort_by_key(|instance| instance.id);
        references.extend(
            project
                .parts
                .iter()
                .map(|part| (part.component.id, part.component.reference.as_str())),
        );
    }
    for part in parts() {
        let component = part.component;
        let symbol_id = part.child.map_or(component.id, |(_, slot)| slot);
        let definition = &project.definitions[part.definition];
        let library = quoted(&definition.library_id());
        let count = component.gates.len().max(1);
        for index in 0..count {
            let gate = component.gates.get(index);
            let at = gate.map_or(component.at, |gate| gate.at);
            let rotation = gate.map_or(component.rotation, |gate| gate.rotation);
            let mirrored = component.mirror ^ gate.is_some_and(|gate| gate.reverse_mirror);
            let gate_number = gate.map_or(0, |gate| gate.gate);
            let unit = gate_number.max(1);
            let placed_id = if unit == 1 { symbol_id } else { ids.next() };
            let local = |point: Point| match gate {
                Some(gate) => component.gate_transform(gate.gate, point.offset(gate.pivot)),
                None => component.transform(point),
            };
            // KiCad turns a symbol, then mirrors it; the native mirror comes first,
            // so a mirrored part's turn runs the other way ([`crate::Component::mirror`]).
            let (turns, mirror) = if mirrored {
                ((4 - rotation % 4) % 4, " (mirror y)")
            } else {
                (rotation, "")
            };
            writeln!(
                out,
                "  (symbol (lib_id {library}) (at {} {}){mirror} (unit {unit})",
                xy(at),
                angle(turns)
            )
            .unwrap();
            writeln!(
                out,
                "    (in_bom {}) (on_board yes) (dnp {}) (uuid \"{}\")",
                if component.fitting.exclude_from_bom { "no" } else { "yes" },
                if component.fitting.do_not_populate { "yes" } else { "no" },
                placed_id
            )
            .unwrap();
            property(
                &mut out,
                "Reference",
                &component.reference,
                local(Point::new(3810, -3810)),
                false,
            );
            property(
                &mut out,
                "Value",
                &component.value,
                local(Point::new(3810, 3810)),
                false,
            );
            property(&mut out, "Footprint", &definition.library_id(), at, true);
            for (name, value) in component.symbol_fields() {
                property(&mut out, &name, &value, at, true);
            }
            for pin in component.symbol.pins.iter().filter(|pin| pin.gate == gate_number) {
                writeln!(
                    out,
                    "    (pin {} (uuid \"{}\"))",
                    quoted(&pin.number),
                    ids.next()
                )
                .unwrap();
            }
            write!(out, "    (instances (project {}", quoted(project.stem)).unwrap();
            if !shared_instances.is_empty() {
                for instance in &shared_instances {
                    let reference = references[&instance.components[&symbol_id]];
                    write!(
                        out,
                        " (path \"/{root}/{}\" (reference {}) (unit {unit}))",
                        instance.id,
                        quoted(reference)
                    )
                    .unwrap();
                }
            } else {
                let path = part.child.map_or_else(
                    || format!("/{root}"),
                    |(sheet, _)| format!("/{root}/{}", sheet.id),
                );
                write!(
                    out,
                    " (path \"{path}\" (reference {}) (unit {unit}))",
                    quoted(&component.reference)
                )
                .unwrap();
            }
            out += "))\n  )\n";
        }
    }
    if is_child {
        for port in ports {
            writeln!(
                out,
                "  (hierarchical_label {} (shape {}) (at {} {}) (effects {FONT} (justify left)) (uuid \"{}\"))",
                quoted(&port.name), shape(&port.shape), xy(port.at), angle(port.rotation), port.id
            ).unwrap();
        }
    } else {
        for sheet in project.sheets() {
            write_sheet(&mut out, project, sheet, root);
        }
        out += "  (sheet_instances (path \"/\" (page \"1\")))\n";
    }
    out += ")\n";
    out
}

fn write_sheet(out: &mut String, project: &Project<'_>, child: Sheet<'_>, root: Uuid) {
    let min = child.symbol.min;
    let max = child.symbol.max;
    let size = Point::new(max.x - min.x, max.y - min.y);
    writeln!(
        out,
        "  (sheet (at {}) (size {}) (stroke (width 0.1524) (type default)) (fill (color 0 0 0 0)) (uuid \"{}\")",
        xy(min), xy(size), child.id,
    ).unwrap();
    property(
        out,
        "Sheetname",
        child.name,
        Point::new(min.x, min.y),
        false,
    );
    property(
        out,
        "Sheetfile",
        &project.child_file(),
        Point::new(min.x, max.y),
        false,
    );
    for pin in &child.symbol.pins {
        writeln!(
            out,
            "    (pin {} {} (at {} {}) (effects {FONT} (justify left bottom)) (uuid \"{}\"))",
            quoted(&pin.name),
            shape(&pin.shape),
            xy(pin.at),
            angle(pin.rotation),
            pin.id,
        )
        .unwrap();
    }
    writeln!(
        out,
        "    (instances (project {} (path \"/{root}\" (page {}))))\n  )",
        quoted(project.stem),
        quoted(child.page_number),
    )
    .unwrap();
}

fn shape(shape: &PortShape) -> &'static str {
    match shape {
        PortShape::Input => "input",
        PortShape::Output => "output",
        PortShape::Bidirectional => "bidirectional",
        PortShape::TriState => "tri_state",
        PortShape::Passive => "passive",
    }
}

pub(super) fn library(project: &Project<'_>) -> String {
    let mut out = "(kicad_symbol_lib (version 20241209) (generator \"BREP\")\n".to_owned();
    for definition in &project.definitions {
        write_definition(&mut out, definition, &definition.name);
    }
    out += ")\n";
    out
}

fn write_definition(out: &mut String, definition: &Definition<'_>, name: &str) {
    let symbol = &definition.component.symbol;
    writeln!(out, "    (symbol {}", quoted(name)).unwrap();
    let hidden = |hide| if hide { " (hide yes)" } else { "" };
    writeln!(
        out,
        "      (pin_names (offset 0.508){})",
        hidden(symbol.hide_pin_names)
    )
    .unwrap();
    if symbol.hide_pin_numbers {
        writeln!(out, "      (pin_numbers (hide yes))").unwrap();
    }
    out.push_str("      (in_bom yes) (on_board yes)\n");
    property(
        out,
        "Reference",
        &symbol.reference_prefix,
        Point::new(0, 2540),
        false,
    );
    let value = symbol
        .properties
        .get("Value")
        .map_or(&definition.name, |value| value);
    property(out, "Value", value, Point::new(0, -2540), false);
    property(
        out,
        "Footprint",
        &definition.library_id(),
        Point::default(),
        true,
    );
    for (key, value) in &symbol.properties {
        if !matches!(key.as_str(), "Reference" | "Value" | "Footprint") {
            property(out, key, value, Point::default(), true);
        }
    }
    if !symbol.description.is_empty()
        && !symbol.properties.contains_key("Description")
        && !symbol.properties.contains_key("ki_description")
    {
        property(
            out,
            "Description",
            &symbol.description,
            Point::default(),
            true,
        );
    }
    let leaf = &definition.name;
    if symbol.gate_count() == 0 {
        writeln!(out, "      (symbol \"{leaf}_0_1\"").unwrap();
        write_graphics(out, symbol, 0, Point::default());
        writeln!(out, "      )\n      (symbol \"{leaf}_1_1\"").unwrap();
        write_pins(out, symbol, 0, Point::default());
        out.push_str("      )\n");
    } else {
        for gate in &definition.component.gates {
            let unit = gate.gate;
            writeln!(out, "      (symbol \"{leaf}_{unit}_1\"").unwrap();
            write_graphics(out, symbol, unit, gate.pivot);
            write_pins(out, symbol, unit, gate.pivot);
            out.push_str("      )\n");
        }
    }
    out.push_str("    )\n");
}

fn write_graphics(out: &mut String, symbol: &crate::Symbol, gate: u32, pivot: Point) {
    let local = |point: Point| Point::new(point.x - pivot.x, point.y - pivot.y);
    for (index, graphic) in symbol.graphics.iter().enumerate() {
        if symbol.graphic_gate(index) != gate {
            continue;
        }
        match graphic {
            Graphic::Path(points) => {
                out.push_str("        (polyline (pts");
                for &point in points {
                    write!(out, " (xy {})", symbol_xy(local(point))).unwrap();
                }
                writeln!(out, ") {STROKE} (fill (type none)))").unwrap();
            }
            Graphic::Circle { center, radius } => {
                writeln!(
                    out,
                    "        (circle (center {}) (radius {}) {STROKE} (fill (type none)))",
                    symbol_xy(local(*center)),
                    mm(*radius)
                )
                .unwrap();
            }
            Graphic::Text {
                at,
                text,
                size,
                angle,
            } => {
                let size = mm(*size);
                writeln!(out, "        (text {} (at {} {}) (effects (font (size {size} {size})) (justify left top)))",
                    quoted(text), symbol_xy(local(*at)), angle * 10).unwrap();
            }
        }
    }
}

fn write_pins(out: &mut String, symbol: &crate::Symbol, gate: u32, pivot: Point) {
    for pin in symbol.pins.iter().filter(|pin| pin.gate == gate) {
        let delta = Point::new(pin.end.x - pin.at.x, pin.end.y - pin.at.y);
        let direction = match (delta.x.signum(), delta.y.signum()) {
            (-1, _) => 180,
            (_, -1) => 90,
            (_, 1) => 270,
            _ => 0,
        };
        let len = mm(delta.x.abs() + delta.y.abs());
        writeln!(
            out,
            "        (pin {} line (at {} {direction}) (length {len}){}",
            pin.electrical_type,
            symbol_xy(Point::new(pin.at.x - pivot.x, pin.at.y - pivot.y)),
            if pin.hidden { " (hide yes)" } else { "" }
        )
        .unwrap();
        writeln!(
            out,
            "          (name {} (effects {FONT})) (number {} (effects {FONT})))",
            quoted(&pin.name),
            quoted(&pin.number)
        )
        .unwrap();
    }
}

fn property(out: &mut String, name: &str, value: &str, at: Point, hidden: bool) {
    let hide = if hidden { " (hide yes)" } else { "" };
    writeln!(
        out,
        "    (property {} {} (at {} 0) (effects {FONT}{hide}))",
        quoted(name),
        quoted(value),
        xy(at)
    )
    .unwrap();
}

fn symbol_xy(point: Point) -> String {
    xy(Point::new(point.x, -point.y))
}

/// A page's notes as KiCad sheet text, polylines and images.
fn write_notes(out: &mut String, notes: &[Note], ids: &mut Ids) {
    let colour = |colour: &Option<Colour>| {
        colour.map_or_else(String::new, |c| {
            let alpha = format!("{:.3}", f64::from(c.alpha) / 1000.);
            let alpha = alpha.trim_end_matches('0').trim_end_matches('.');
            format!(" (color {} {} {} {alpha})", c.red, c.green, c.blue)
        })
    };
    for note in notes {
        match note {
            Note::Text(text) => {
                let mut font = format!("(size {} {})", mm(text.height), mm(text.width));
                if text.bold {
                    font += " (bold yes)";
                }
                if text.italic {
                    font += " (italic yes)";
                }
                font += &colour(&text.colour);
                let horizontal = match text.horizontal {
                    Horizontal::Left => Some("left"),
                    Horizontal::Center => None,
                    Horizontal::Right => Some("right"),
                };
                let vertical = match text.vertical {
                    Vertical::Top => Some("top"),
                    Vertical::Center => None,
                    Vertical::Bottom => Some("bottom"),
                };
                let words: Vec<_> = [horizontal, vertical].into_iter().flatten().collect();
                let justify =
                    if words.is_empty() { String::new() } else { format!(" (justify {})", words.join(" ")) };
                writeln!(
                    out,
                    "  (text {} (exclude_from_sim no) (at {} {}) (effects (font {font}){justify}) (uuid \"{}\"))",
                    quoted(&text.text),
                    xy(text.at),
                    text.angle,
                    ids.next()
                )
                .unwrap();
            }
            Note::Line(line) => {
                let points: Vec<_> = line.points.iter().map(|p| format!("(xy {})", xy(*p))).collect();
                let style = match line.style {
                    LineStyle::Default => "default",
                    LineStyle::Solid => "solid",
                    LineStyle::Dash => "dash",
                    LineStyle::Dot => "dot",
                    LineStyle::DashDot => "dash_dot",
                    LineStyle::DashDotDot => "dash_dot_dot",
                };
                writeln!(
                    out,
                    "  (polyline (pts {}) (stroke (width {}) (type {style}){}) (fill (type none)) (uuid \"{}\"))",
                    points.join(" "),
                    mm(line.width),
                    colour(&line.colour),
                    ids.next()
                )
                .unwrap();
            }
            Note::Image(image) => super::images::write(out, image, ids),
        }
    }
}
