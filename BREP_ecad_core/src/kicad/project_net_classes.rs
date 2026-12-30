//! The KiCad project settings for explicitly assigned routing classes.
//! PCB editors read the assignment table. A schematic update rebuilds that
//! table from the label properties, so the writer carries both records.

use super::Expr;
use crate::board::{DEFAULT_CLASS, DesignRules, NetClass};
use crate::{Document, Label, Uuid};
use serde_json::{Value, json};
use std::collections::{BTreeMap, BTreeSet};

pub(super) const LABEL_PROPERTY: &str = "Netclass";
// KiCad PCB lengths are signed 32-bit nanometres.
const MAX_CLASS_UM: i32 = i32::MAX / 1000;

pub(super) fn net_name(label: &str, local: bool, child: Option<&str>) -> String {
    match (local, child) {
        (true, Some(child)) => format!("/{child}/{label}"),
        (true, None) => format!("/{label}"),
        (false, _) => label.to_owned(),
    }
}

pub(super) fn label_class(label: &Expr) -> Result<Option<&str>, String> {
    let mut properties = label
        .list()
        .iter()
        .filter(|value| value.head() == "property")
        .filter(|value| matches!(value.arg(1), LABEL_PROPERTY | "Net Class"));
    let Some(property) = properties.next() else {
        return Ok(None);
    };
    let class = property.arg(2);
    if class.is_empty() || properties.next().is_some() {
        return Err(format!(
            "KiCad label '{}' needs one explicit net class",
            label.arg(1)
        ));
    }
    Ok(Some(class))
}

pub(super) fn add_assignment(
    assignments: &mut BTreeMap<String, String>,
    net: String,
    class: &str,
) -> Result<(), String> {
    if let Some(previous) = assignments.insert(net.clone(), class.to_owned())
        && previous != class
    {
        return Err(format!(
            "KiCad net '{net}' assigns both net class '{previous}' and '{class}'"
        ));
    }
    Ok(())
}

pub(super) fn read_assignments(settings: &Value) -> Result<BTreeMap<String, String>, String> {
    if !settings.is_null() {
        let fields = settings.as_object().ok_or("Invalid KiCad net_settings")?;
        for key in fields.keys() {
            if !matches!(
                key.as_str(),
                "meta" | "classes" | "net_colors" | "netclass_assignments" | "netclass_patterns"
            ) {
                return Err(format!(
                    "KiCad net class settings have unsupported field '{key}'"
                ));
            }
        }
        if let Some(revision) = settings.pointer("/meta/version")
            && !matches!(revision.as_u64(), Some(4 | 5))
        {
            return Err(format!(
                "Unsupported KiCad net settings revision {revision}"
            ));
        }
    }
    if let Some(patterns) = settings.get("netclass_patterns")
        && !patterns.is_null()
    {
        let patterns = patterns
            .as_array()
            .ok_or("Invalid KiCad net class patterns")?;
        if let Some(pattern) = patterns.first() {
            return Err(format!(
                "KiCad net class '{}' has unsupported assignment pattern '{}'",
                pattern["netclass"].as_str().unwrap_or("?"),
                pattern["pattern"].as_str().unwrap_or("?")
            ));
        }
    }
    if let Some(colours) = settings.get("net_colors")
        && !colours.is_null()
        && !colours
            .as_object()
            .is_some_and(|colours| colours.is_empty())
    {
        return Err("KiCad per-net colours (net_colors) are outside this import slice".into());
    }
    let mut assignments = BTreeMap::new();
    if let Some(values) = settings.get("netclass_assignments")
        && !values.is_null()
    {
        let table = values
            .as_object()
            .ok_or("Invalid KiCad netclass_assignments table")?;
        for (net, classes) in table {
            let values = classes
                .as_array()
                .ok_or_else(|| format!("Invalid KiCad net class assignment for net '{net}'"))?;
            let [name] = values.as_slice() else {
                return Err(format!(
                    "KiCad net '{net}' needs one explicit net class, found {classes}"
                ));
            };
            let name = name
                .as_str()
                .filter(|name| !name.is_empty())
                .ok_or_else(|| format!("Invalid KiCad net class name for net '{net}'"))?;
            add_assignment(&mut assignments, net.clone(), name)?;
        }
    }
    Ok(assignments)
}

/// Refuse a net class field the native model cannot hold; return a warning
/// for each field it leaves out without changing the board.
pub(super) fn check_class_fields(name: &str, class: &Value, kept: &mut crate::board::kept::Kept) -> Result<Vec<String>, String> {
    let fields = class.as_object().ok_or("Invalid KiCad net class")?;
    let mut warnings = Vec::new();
    for (key, value) in fields {
        if super::project::kept::class_field(key, value) {
            kept.classes.entry(name.to_owned()).or_default().insert(key.clone(), value.clone());
            continue;
        }
        let supported = match key.as_str() {
            "name" | "clearance" | "track_width" | "via_diameter" | "via_drill" | "priority" => {
                true
            }
            // Held on the class ([`NetClass::diff_pair_width`]) and written back.
            "diff_pair_width" | "diff_pair_gap" => value.is_null() || value.is_number(),
            // The gap between a pair's vias: no native rule holds it.
            "diff_pair_via_gap" if value.is_number() => {
                warnings.push(format!(
                    "KiCad net class '{name}' field 'diff_pair_via_gap' ({value} mm) is not carried"
                ));
                true
            }
            "pcb_color" | "schematic_color" => {
                value.is_null() || value.as_str() == Some("rgba(0, 0, 0, 0.000)")
            }
            "description" | "tuning_profile" => value.is_null() || value.as_str() == Some(""),
            "bus_width" | "wire_width" | "line_style" | "diff_pair_via_gap" | "microvia_diameter"
            | "microvia_drill" => value.is_null(),
            _ => false,
        };
        if !supported {
            return Err(format!(
                "KiCad net class '{name}' has unsupported field '{key}'"
            ));
        }
    }
    Ok(warnings)
}

pub(super) fn read_class(name: &str, class: &Value) -> Result<(u32, NetClass), String> {
    check_class_name(name)?;
    let read_um = |key: &str| {
        let v = class[key]
            .as_f64()
            .filter(|v| (0. ..=f64::from(MAX_CLASS_UM) / 1000.).contains(v))
            .ok_or_else(|| format!("KiCad net class '{name}' needs a valid '{key}'"))?
            * 1000.;
        let rounded = v.round();
        if (v - rounded).abs() > 1.0e-8 {
            return Err(format!(
                "KiCad net class '{name}' field '{key}' is not an exact micrometre value"
            ));
        }
        Ok(rounded as i32)
    };
    // A width or gap KiCad leaves unset is null or absent.
    let optional_um = |key: &str| match class.get(key) {
        None | Some(Value::Null) => Ok(None),
        Some(_) => read_um(key).map(Some),
    };
    let priority = match class.get("priority") {
        None if name == DEFAULT_CLASS => Some(i32::MAX as u32),
        Some(value) => value.as_u64().and_then(|v| u32::try_from(v).ok()),
        None => None,
    }
    .filter(|&priority| {
        if name == DEFAULT_CLASS {
            priority == i32::MAX as u32
        } else {
            priority < i32::MAX as u32
        }
    })
    .ok_or_else(|| format!("KiCad net class '{name}' has invalid priority"))?;
    Ok((
        priority,
        NetClass {
            name: name.to_owned(),
            clearance: read_um("clearance")?,
            track_width: read_um("track_width")?,
            via_diameter: read_um("via_diameter")?,
            via_drill: read_um("via_drill")?,
            patterns: Vec::new(),
            diff_pair_width: optional_um("diff_pair_width")?,
            diff_pair_gap: optional_um("diff_pair_gap")?,
        },
    ))
}

pub(super) fn check_assignments(
    rules: &DesignRules,
    known_nets: &BTreeSet<&str>,
) -> Result<(), String> {
    for (net, name) in &rules.net_class_of {
        if !known_nets.contains(net.as_str()) {
            return Err(format!(
                "Net class '{name}' is assigned to unknown net '{net}'"
            ));
        }
        if !rules.net_classes.iter().any(|class| class.name == *name) {
            return Err(format!(
                "Net '{net}' is explicitly assigned to unsupported or undefined net class '{name}'"
            ));
        }
    }
    Ok(())
}

pub(super) fn write_settings(settings: &mut Value, rules: &DesignRules) {
    if rules.net_classes.is_empty() {
        return;
    }
    let mm = |um| f64::from(um) / 1000.;
    settings["board"]["design_settings"]["rules"]["min_clearance"] =
        json!(mm(rules.min_clearance()));
    let net_settings = &mut settings["net_settings"];
    let classes = net_settings["classes"].as_array_mut().unwrap();
    classes[0]["priority"] = json!(i32::MAX);
    for (index, class) in rules.net_classes.iter().enumerate() {
        classes.push(json!({
            "name": class.name,
            "clearance": mm(class.clearance),
            "track_width": mm(class.track_width),
            "via_diameter": mm(class.via_diameter),
            "via_drill": mm(class.via_drill),
            "priority": index,
        }));
        let written = classes.last_mut().unwrap();
        for (key, value) in [("diff_pair_width", class.diff_pair_width), ("diff_pair_gap", class.diff_pair_gap)] {
            if let Some(value) = value {
                written[key] = json!(mm(value));
            }
        }
    }
    if !rules.net_class_of.is_empty() {
        net_settings["netclass_assignments"] = json!(
            rules
                .net_class_of
                .iter()
                .map(|(net, class)| (net, [class]))
                .collect::<BTreeMap<_, _>>()
        );
    }
}

/// The checks on the classes themselves that a KiCad project must pass: a
/// name KiCad can store, no pattern BREP cannot write back, and settings in
/// KiCad's range. The import runs these; whether each assigned net has a
/// schematic label to carry its class is the export's question
/// ([`export_labels`]).
pub(super) fn check_classes(rules: &DesignRules) -> Result<(), String> {
    let default = rules.default_class();
    for class in std::iter::once(&default).chain(&rules.net_classes) {
        check_class_name(&class.name)?;
        if let Some(pattern) = class.patterns.first() {
            return Err(format!(
                "KiCad export cannot preserve pattern '{pattern}' on net class '{}'",
                class.name
            ));
        }
        for (field, value) in [
            ("clearance", class.clearance),
            ("track_width", class.track_width),
            ("via_diameter", class.via_diameter),
            ("via_drill", class.via_drill),
        ] {
            if value > MAX_CLASS_UM {
                return Err(format!(
                    "KiCad export cannot represent '{field}' on net class '{}'",
                    class.name
                ));
            }
        }
    }
    Ok(())
}

pub(super) fn export_labels(
    document: &Document,
    known_nets: &BTreeSet<&str>,
) -> Result<BTreeMap<Uuid, String>, String> {
    let rules = &document.board.rules;
    if rules.net_classes.is_empty() && rules.net_class_of.is_empty() {
        return Ok(BTreeMap::new());
    }
    check_classes(rules)?;
    check_assignments(rules, known_nets)?;
    let mut assigned = BTreeMap::new();
    let mut covered = BTreeSet::new();
    let mut collect = |labels: &[Label],
                       globals: Option<&BTreeSet<Uuid>>,
                       pages: &[Option<&str>]| {
        for label in labels {
            let names: BTreeSet<_> = match globals {
                Some(globals) => pages
                    .iter()
                    .map(|&page| net_name(&label.name, !globals.contains(&label.id), page))
                    .collect(),
                None => BTreeSet::from([label.name.clone()]),
            };
            let Some(class) = names.first().and_then(|name| rules.net_class_of.get(name)) else {
                continue;
            };
            if names
                .iter()
                .all(|name| rules.net_class_of.get(name) == Some(class))
                && names.iter().any(|name| !covered.contains(name))
            {
                assigned.insert(label.id, class.clone());
                covered.extend(names);
            }
        }
    };
    if let Some(hierarchy) = &document.hierarchy {
        collect(
            &document.labels,
            Some(&hierarchy.root_global_labels),
            &[None],
        );
        let child = &hierarchy.child;
        collect(
            &child.labels,
            Some(&child.global_labels),
            &[Some(child.name.as_str())],
        );
    } else if let Some(hierarchy) = &document.repeated_hierarchy {
        collect(
            &document.labels,
            Some(&hierarchy.root_global_labels),
            &[None],
        );
        for (child, instances) in hierarchy.files() {
            let pages: Vec<_> = instances
                .iter()
                .map(|sheet| Some(sheet.name.as_str()))
                .collect();
            collect(&child.labels, Some(&child.global_labels), &pages);
        }
    } else {
        collect(&document.labels, None, &[None]);
    }
    if let Some((net, class)) = rules
        .net_class_of
        .iter()
        .find(|(net, _)| !covered.contains(*net))
    {
        return Err(format!(
            "KiCad export needs an unambiguous schematic label for net '{net}' assigned to class '{class}'"
        ));
    }
    Ok(assigned)
}

fn check_class_name(name: &str) -> Result<(), String> {
    if name.contains([',', '"', '{', '}', '\\']) || name.chars().any(char::is_control) {
        return Err(format!("KiCad net class name '{name}' cannot round-trip"));
    }
    Ok(())
}
