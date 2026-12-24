use super::{ChildSchematic, Expr, field, property, rotation, xy};
use crate::hierarchy::repeated::{ChildInstance, RepeatedHierarchy, SharedChild, SheetFile};
use crate::hierarchy::{ChildSheet, Hierarchy, Port, PortShape, SheetSymbol};
use crate::{Point, Uuid};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};

pub(super) struct Source {
    /// One parsed schematic per child file, in the order of the layout's files.
    pub schematics: Vec<Expr>,
    pub layout: Layout,
    /// What the reading changed, named for the user.
    pub warnings: Vec<String>,
}

pub(super) enum Layout {
    Single(Hierarchy),
    Repeated(RepeatedHierarchy),
}

pub(super) fn check_project_settings(settings: &Value) -> Result<(), String> {
    if settings
        .pointer("/schematic/top_level_sheets")
        .and_then(Value::as_array)
        .is_some_and(|sheets| sheets.len() > 1)
    {
        return Err(
            "Multiple top-level KiCad schematic sheets are outside this import stage".into(),
        );
    }
    if settings
        .pointer("/schematic/bus_aliases")
        .and_then(Value::as_object)
        .is_some_and(|aliases| !aliases.is_empty())
    {
        return Err("KiCad schematic bus aliases are outside this import stage".into());
    }
    Ok(())
}

pub(super) fn read(
    root: &Expr,
    project: &str,
    child_file: impl FnMut(&str) -> Result<ChildSchematic, String>,
) -> Result<Option<Source>, String> {
    let mut source = read_layout(root, project, child_file)?;
    if let Some(Source { layout: Layout::Repeated(hierarchy), warnings, .. }) = &mut source {
        let order: Vec<Uuid> = root
            .list()
            .iter()
            .filter(|item| item.head() == "sheet")
            .map(|sheet| uuid(sheet, "child sheet instance"))
            .collect::<Result<_, _>>()?;
        warnings.extend(renumber_pages(hierarchy, &order));
    }
    Ok(source)
}

/// KiCad lets two sheet symbols carry one page number (placements of one
/// sheet often do); BREP numbers each page once. In the root's order the
/// first keeps its number and each later one takes the next number no sheet
/// uses, named in the warning. The export writes the new numbers.
fn renumber_pages(hierarchy: &mut RepeatedHierarchy, order: &[Uuid]) -> Option<String> {
    let mut instances: Vec<&mut ChildInstance> = hierarchy
        .instances
        .iter_mut()
        .chain(hierarchy.other_files.iter_mut().flat_map(|file| file.instances.iter_mut()))
        .collect();
    instances.sort_by_key(|instance| order.iter().position(|id| *id == instance.id));
    let numbers: BTreeSet<String> = instances.iter().map(|i| i.page_number.clone()).collect();
    let mut next = numbers.iter().filter_map(|n| n.parse::<u64>().ok()).max().unwrap_or(1);
    let mut used = BTreeSet::new();
    let mut moved = Vec::new();
    for instance in instances {
        if instance.page_number.trim().is_empty() || used.insert(instance.page_number.clone()) {
            continue;
        }
        next += 1;
        moved.push(format!("'{}' {} to {next}", instance.name, instance.page_number));
        instance.page_number = next.to_string();
        used.insert(instance.page_number.clone());
    }
    (!moved.is_empty()).then(|| {
        format!(
            "KiCad sheets share page numbers; BREP numbers each page once, so later sheets are renumbered in the root's order: {}",
            moved.join(", ")
        )
    })
}

fn read_layout(
    root: &Expr,
    project: &str,
    mut child_file: impl FnMut(&str) -> Result<ChildSchematic, String>,
) -> Result<Option<Source>, String> {
    refuse_buses(root)?;
    let sheets: Vec<_> = root
        .list()
        .iter()
        .filter(|item| item.head() == "sheet")
        .collect();
    let Some(first) = sheets.first() else {
        return Ok(None);
    };
    // Root sheet symbols grouped by the child file they place, in root order.
    let mut files: Vec<(&str, std::path::PathBuf, String, Vec<&Expr>)> = Vec::new();
    for sheet in &sheets {
        let name = property(sheet, "Sheetfile")?;
        let source = child_file(name)?;
        if let Some(group) = files.iter_mut().find(|group| group.1 == source.path) {
            group.3.push(*sheet);
        } else {
            files.push((name, source.path, source.text, vec![*sheet]));
        }
    }
    let root_id = uuid(root, "root sheet")?;
    if files.len() > 1 {
        return read_files(root_id, project, &sheets, files).map(Some);
    }
    let (file, _, text, _) = files.pop().expect("a root sheet symbol");
    let (schematic, child_file_id, ports) = read_child(file, &text, root_id)?;

    let layout = if sheets.len() == 1 {
        let page = first
            .child("instances")
            .and_then(|instances| instances.child("project"))
            .and_then(|project| project.child("path"))
            .and_then(|path| path.child("page"))
            .map_or("2", |page| page.arg(1));
        let instance = sheet_instance(first, page)?;
        if instance.id == root_id {
            return Err(format!("Cyclic KiCad sheet instance '{file}'"));
        }
        Layout::Single(Hierarchy {
            root: root_id,
            root_global_labels: BTreeSet::new(),
            imported_net_names: Vec::new(),
            child: ChildSheet {
                id: instance.id,
                name: instance.name,
                page_number: instance.page_number,
                symbol: instance.symbol,
                components: BTreeSet::new(),
                wires: Vec::new(),
                junctions: BTreeSet::new(),
                labels: Vec::new(),
                global_labels: BTreeSet::new(),
                ports,
                notes: Vec::new(),
            },
        })
    } else {
        let mut names = BTreeSet::new();
        let mut ids = BTreeSet::from([root_id, child_file_id]);
        let instances = read_instances(&sheets, project, root_id, &mut names, &mut ids)?;
        Layout::Repeated(RepeatedHierarchy {
            root: root_id,
            root_global_labels: BTreeSet::new(),
            child: shared_child(child_file_id, ports),
            instances,
            other_files: Vec::new(),
            imported_net_names: Vec::new(),
        })
    };
    Ok(Some(Source {
        schematics: vec![schematic],
        layout,
        warnings: Vec::new(),
    }))
}

/// Direct child sheets drawn from more than one file. Each file is read once
/// and shared by every root sheet symbol that places it.
fn read_files(
    root_id: Uuid,
    project: &str,
    sheets: &[&Expr],
    files: Vec<(&str, std::path::PathBuf, String, Vec<&Expr>)>,
) -> Result<Source, String> {
    let mut schematics = Vec::with_capacity(files.len());
    let mut sheet_files = Vec::with_capacity(files.len());
    let mut file_ids = BTreeSet::from([root_id]);
    for (file, _, text, _) in &files {
        let (schematic, mut file_id, ports) = read_child(file, text, root_id)?;
        // A child file copied on disk keeps its source's UUID, which KiCad
        // accepts. The native drawing takes a fresh one; nothing else reads it.
        while !file_ids.insert(file_id) {
            file_id = Uuid::new_v4();
        }
        schematics.push(schematic);
        sheet_files.push(SheetFile {
            child: shared_child(file_id, ports),
            instances: Vec::new(),
        });
    }
    let mut names = BTreeSet::new();
    let mut ids = file_ids;
    for (index, (_, _, _, placed)) in files.iter().enumerate() {
        sheet_files[index].instances = read_instances(placed, project, root_id, &mut names, &mut ids)?;
    }
    debug_assert_eq!(
        sheets.len(),
        sheet_files.iter().map(|file| file.instances.len()).sum::<usize>()
    );
    let first = sheet_files.remove(0);
    Ok(Source {
        schematics,
        layout: Layout::Repeated(RepeatedHierarchy {
            root: root_id,
            root_global_labels: BTreeSet::new(),
            child: first.child,
            instances: first.instances,
            other_files: sheet_files,
            imported_net_names: Vec::new(),
        }),
        warnings: Vec::new(),
    })
}

/// Parse one child file and check what this import supports in it.
fn read_child(file: &str, text: &str, root_id: Uuid) -> Result<(Expr, Uuid, Vec<Port>), String> {
    let schematic =
        super::parse(text).map_err(|error| format!("Child schematic '{file}': {error}"))?;
    if schematic.head() != "kicad_sch" {
        return Err(format!("Child schematic '{file}' is not a KiCad schematic"));
    }
    let child_revision = field(&schematic, "version")?;
    if super::schematic_edition(child_revision).is_none() {
        return Err(format!(
            "Child schematic '{file}' uses unsupported KiCad schematic revision {child_revision}"
        ));
    }
    let child_file_id = uuid(&schematic, "child file")?;
    if child_file_id == root_id {
        return Err(format!(
            "Cyclic KiCad child schematic '{file}' refers to the root sheet"
        ));
    }
    refuse_buses(&schematic)?;
    if let Some(nested) = schematic.child("sheet") {
        let name = property(nested, "Sheetfile")?;
        return Err(format!(
            "Nested KiCad child sheet '{name}' is outside this import stage"
        ));
    }
    let ports = schematic
        .list()
        .iter()
        .filter(|item| item.head() == "hierarchical_label")
        .map(|item| read_port(item, false))
        .collect::<Result<_, _>>()?;
    Ok((schematic, child_file_id, ports))
}

fn read_instances(
    sheets: &[&Expr],
    project: &str,
    root_id: Uuid,
    names: &mut BTreeSet<String>,
    ids: &mut BTreeSet<Uuid>,
) -> Result<Vec<ChildInstance>, String> {
    let root_path = format!("/{root_id}");
    let mut instances = Vec::with_capacity(sheets.len());
    for sheet in sheets {
        let name = property(sheet, "Sheetname")?;
        if !names.insert(name.to_owned()) {
            return Err(format!("Duplicate repeated KiCad sheet name '{name}'"));
        }
        let path = instance_record(sheet, project, &root_path, name)?;
        let page = field(path, "page").map_err(|error| format!("Sheet '{name}': {error}"))?;
        let instance = sheet_instance(sheet, page)?;
        if !ids.insert(instance.id) {
            return Err(format!(
                "Repeated KiCad sheet '{name}' has a duplicate or cyclic instance ID"
            ));
        }
        instances.push(instance);
    }
    Ok(instances)
}

fn shared_child(id: Uuid, ports: Vec<Port>) -> SharedChild {
    SharedChild {
        id,
        slots: BTreeMap::new(),
        wires: Vec::new(),
        junctions: BTreeSet::new(),
        labels: Vec::new(),
        global_labels: BTreeSet::new(),
        ports,
        no_connects: Vec::new(),
        power_flags: Vec::new(),
        notes: Vec::new(),
    }
}

/// Select the active project's annotation for exactly this occurrence path.
/// The instance annotation of `item` for the sheet path `path`. KiCad files
/// each annotation under the name the project had when it was saved, and keeps
/// the old ones when the project is renamed; like KiCad, the record for the
/// path is read under any project name. The current project's record wins;
/// failing that, the records under earlier names are taken when they agree on
/// the reference, unit and page, and refused by name when they do not.
pub(super) fn instance_record<'a>(
    item: &'a Expr,
    project: &str,
    path: &str,
    name: &str,
) -> Result<&'a Expr, String> {
    let records: Vec<(&str, &Expr)> = item
        .child("instances")
        .into_iter()
        .flat_map(|items| items.list())
        .filter(|record| record.head() == "project")
        .flat_map(|record| record.list().iter().map(move |path| (record.arg(1), path)))
        .filter(|(_, record)| record.head() == "path" && record.arg(1) == path)
        .collect();
    let current: Vec<_> = records.iter().filter(|(owner, _)| *owner == project).collect();
    match current.as_slice() {
        [(_, record)] => return Ok(record),
        [] => {}
        _ => {
            return Err(format!(
                "'{name}' has duplicate KiCad instance annotations for '{path}'"
            ));
        }
    }
    let annotation = |record: &Expr| {
        ["reference", "unit", "page"].map(|key| record.child(key).map(|value| value.arg(1).to_owned()))
    };
    let Some(&(first_project, first)) = records.first() else {
        return Err(format!(
            "'{name}' has no KiCad instance annotation for '{path}' in project '{project}' or under an earlier project name"
        ));
    };
    if let Some((other, _)) = records.iter().find(|(_, record)| annotation(record) != annotation(first)) {
        return Err(format!(
            "'{name}' has KiCad instance annotations for '{path}' that differ between earlier project names '{first_project}' and '{other}'"
        ));
    }
    Ok(first)
}

/// The earlier project names an annotation was read under: for each symbol
/// and sheet in `source` with no annotation under `project`, the project
/// names its annotations are filed under.
pub(super) fn earlier_project_names(source: &Expr, project: &str, names: &mut BTreeSet<String>) {
    for item in source.list().iter().filter(|item| matches!(item.head(), "symbol" | "sheet")) {
        let owners: Vec<_> = item
            .child("instances")
            .into_iter()
            .flat_map(|items| items.list())
            .filter(|record| record.head() == "project")
            .map(|record| record.arg(1))
            .collect();
        if !owners.contains(&project) {
            names.extend(owners.into_iter().map(str::to_owned));
        }
    }
}

fn sheet_instance(sheet: &Expr, page: &str) -> Result<ChildInstance, String> {
    let name = property(sheet, "Sheetname")?;
    for (key, unsupported) in [("dnp", "yes"), ("in_bom", "no"), ("on_board", "no")] {
        if sheet
            .child(key)
            .is_some_and(|flag| flag.arg(1) == unsupported)
        {
            return Err(format!(
                "KiCad child sheet '{name}' has unsupported placement setting '{key}'"
            ));
        }
    }
    let at = xy(sheet.required("at")?)?;
    let size = xy(sheet.required("size")?)?;
    let max =
        at.x.checked_add(size.x)
            .zip(at.y.checked_add(size.y))
            .map(|(x, y)| Point::new(x, y))
            .ok_or_else(|| format!("KiCad child sheet '{name}' bounds are out of range"))?;
    let pins = sheet
        .list()
        .iter()
        .filter(|item| item.head() == "pin")
        .map(|item| read_port(item, true))
        .collect::<Result<_, _>>()?;
    Ok(ChildInstance {
        id: uuid(sheet, "child sheet instance")?,
        name: name.to_owned(),
        page_number: page.to_owned(),
        symbol: SheetSymbol { min: at, max, pins },
        components: BTreeMap::new(),
    })
}

fn refuse_buses(schematic: &Expr) -> Result<(), String> {
    if let Some(item) = schematic.list().iter().find(|item| {
        matches!(
            item.head(),
            "bus" | "bus_entry" | "bus_alias" | "port_alias"
        )
    }) {
        return Err(format!(
            "KiCad schematic '{}' requires bus support",
            item.head()
        ));
    }
    Ok(())
}

fn uuid(item: &Expr, description: &str) -> Result<Uuid, String> {
    let raw = field(item, "uuid")?;
    raw.parse()
        .map_err(|_| format!("Invalid {description} UUID '{raw}'"))
}

fn read_port(item: &Expr, parent: bool) -> Result<Port, String> {
    let name = item.arg(1);
    if name.contains(['[', ']', '{', '}']) {
        return Err(format!("KiCad sheet port '{name}' requires bus support"));
    }
    let shape = match if parent {
        item.arg(2)
    } else {
        field(item, "shape")?
    } {
        "input" => PortShape::Input,
        "output" => PortShape::Output,
        "bidirectional" => PortShape::Bidirectional,
        "tri_state" => PortShape::TriState,
        "passive" => PortShape::Passive,
        other => {
            return Err(format!(
                "KiCad sheet port '{name}' has unsupported shape '{other}'"
            ));
        }
    };
    let at = item.required("at")?;
    Ok(Port {
        id: uuid(item, "sheet port")?,
        name: name.into(),
        at: xy(at)?,
        rotation: rotation(at)?,
        shape,
    })
}
