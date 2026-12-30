use super::{ChildInstance, RepeatedHierarchy, SharedChild};
use crate::hierarchy::Page;
use crate::hierarchy::page::{follow_moved_ports, port_label};
use crate::{Document, DocumentKind, Point, Terminal, Uuid};
use std::collections::{BTreeMap, BTreeSet};

impl RepeatedHierarchy {
    fn members(&self) -> impl Iterator<Item = Uuid> + '_ {
        self.all_instances()
            .flat_map(|instance| instance.components.values().copied())
    }

    /// The physical copies of each file's pin markers, for every instance.
    pub(crate) fn physical_markers(
        &self,
        markers: impl Fn(&SharedChild) -> &[Terminal],
    ) -> Vec<Terminal> {
        self.files()
            .flat_map(|(child, instances)| {
                let markers = markers(child);
                instances.iter().flat_map(move |instance| {
                    markers.iter().filter_map(|terminal| {
                        Some(Terminal {
                            component: *instance.components.get(&terminal.component)?,
                            pin: terminal.pin.clone(),
                        })
                    })
                })
            })
            .collect()
    }
}

impl Document {
    /// An assembly or board edit cannot delete a physical copy of a shared slot.
    pub fn repeated_component_removal_refusal(&self, component: Uuid) -> Option<String> {
        let sheet = self
            .repeated_hierarchy
            .as_ref()?
            .all_instances()
            .find(|sheet| sheet.components.values().any(|id| *id == component))?;
        let part = self.components.iter().find(|part| part.id == component)?;
        Some(format!(
            "Removing {} from repeated sheet '{}' requires changing all instances",
            part.reference, sheet.name,
        ))
    }

    pub(in crate::hierarchy) fn repeated_schematic_page(&self, page: Page) -> Option<Self> {
        let hierarchy = self.repeated_hierarchy.as_ref()?;
        let mut drawing = self.clone();
        drawing.repeated_hierarchy = None;
        match page {
            Page::Root => {
                let members: BTreeSet<_> = hierarchy.members().collect();
                drawing
                    .components
                    .retain(|component| !members.contains(&component.id));
                drawing.labels.extend(
                    hierarchy
                        .all_instances()
                        .flat_map(|instance| &instance.symbol.pins)
                        .map(port_label),
                );
            }
            Page::Instance(id) => {
                let (shared, instance) = hierarchy.file_of(id)?;
                let members: BTreeSet<_> = instance.components.values().copied().collect();
                drawing.kind = DocumentKind::Schematic;
                drawing.title = instance.name.clone();
                drawing
                    .components
                    .retain(|component| members.contains(&component.id));
                drawing.wires.clone_from(&shared.wires);
                drawing.junctions.clone_from(&shared.junctions);
                drawing.labels.clone_from(&shared.labels);
                drawing.no_connects.clone_from(&shared.no_connects);
                drawing.power_flags.clone_from(&shared.power_flags);
                drawing.notes.clone_from(&shared.notes);
                drawing.zones.clear();
                drawing.board_zone = None;
                remap_terminals(&mut drawing, &instance.components, &instance.name).ok()?;
                drawing.labels.extend(shared.ports.iter().map(port_label));
            }
            Page::Child => return None,
        }
        drawing.replace_board(crate::board::Board::default());
        Some(drawing)
    }

    pub(in crate::hierarchy) fn apply_repeated_page(
        &mut self,
        page: Page,
        drawing: Document,
        moved: Option<(Uuid, Point)>,
    ) -> Result<(), String> {
        let mut updated = self.clone();
        let mut hierarchy = updated
            .repeated_hierarchy
            .take()
            .ok_or("No repeated schematic hierarchy")?;
        match page {
            Page::Root => hierarchy.apply_root(&mut updated, drawing, moved)?,
            Page::Instance(id) => {
                let (child, instances) = hierarchy
                    .file_of_mut(id)
                    .ok_or("The repeated sheet instance no longer exists")?;
                apply_instance(child, instances, &mut updated, id, drawing)?;
            }
            Page::Child => return Err("Select a repeated child sheet instance".into()),
        }
        let components: BTreeSet<_> = updated
            .components
            .iter()
            .map(|component| component.id)
            .collect();
        updated
            .board
            .placements
            .retain(|placement| components.contains(&placement.component));
        hierarchy.imported_net_names.retain(|binding| {
            binding
                .terminals
                .iter()
                .all(|terminal| components.contains(&terminal.component))
        });
        updated.repeated_hierarchy = Some(hierarchy);
        // A page edit can mirror the first part, or the last one back.
        updated.refresh_version();
        updated.validate()?;
        *self = updated;
        Ok(())
    }
}

impl RepeatedHierarchy {
    fn apply_root(
        &mut self,
        document: &mut Document,
        mut drawing: Document,
        moved: Option<(Uuid, Point)>,
    ) -> Result<(), String> {
        if let Some((id, offset)) = moved {
            let instance = self
                .all_instances_mut()
                .find(|instance| instance.id == id)
                .ok_or("The repeated sheet symbol no longer exists")?;
            instance.symbol.min = instance.symbol.min.offset(offset);
            instance.symbol.max = instance.symbol.max.offset(offset);
        }
        let mut moved_ports = BTreeMap::new();
        let mut port_ids = BTreeSet::new();
        for instance in self.all_instances_mut() {
            for pin in &mut instance.symbol.pins {
                let label = drawing
                    .labels
                    .iter()
                    .find(|label| label.id == pin.id && label.name == pin.name)
                    .ok_or_else(|| {
                        format!(
                            "Edit shared port '{}' on the child page of '{}'",
                            pin.name, instance.name
                        )
                    })?;
                if pin.at != label.at {
                    moved_ports.insert(pin.at, label.at);
                }
                pin.at = label.at;
                pin.rotation = label.rotation;
                port_ids.insert(pin.id);
            }
        }
        drawing.labels.retain(|label| !port_ids.contains(&label.id));
        follow_moved_ports(&mut drawing.wires, &moved_ports);
        self.root_global_labels
            .retain(|id| drawing.labels.iter().any(|label| label.id == *id));

        let members: BTreeSet<_> = self.members().collect();
        if drawing
            .components
            .iter()
            .any(|component| members.contains(&component.id))
        {
            return Err("Repeated child components are edited on their own sheet".into());
        }
        let mut root_parts: BTreeMap<_, _> = drawing
            .components
            .into_iter()
            .map(|component| (component.id, component))
            .collect();
        document.components = std::mem::take(&mut document.components)
            .into_iter()
            .filter_map(|component| {
                if members.contains(&component.id) {
                    Some(component)
                } else {
                    root_parts.remove(&component.id)
                }
            })
            .collect();
        document.components.extend(root_parts.into_values());
        document.wires = drawing.wires;
        document.junctions = drawing.junctions;
        document.labels = drawing.labels;
        document.no_connects = drawing.no_connects;
        document.power_flags = drawing.power_flags;
        document.notes = drawing.notes;
        Ok(())
    }
}

/// Apply an edit of one instance page to its file's shared drawing and to the
/// physical copies on every sheet of that file. Other files are untouched.
fn apply_instance(
    child: &mut SharedChild,
    instances: &mut [ChildInstance],
    document: &mut Document,
    id: Uuid,
    mut drawing: Document,
) -> Result<(), String> {
    let instance = instances
        .iter()
        .find(|instance| instance.id == id)
        .ok_or("The repeated sheet instance no longer exists")?;
    let name = instance.name.clone();
    let bindings = instance.components.clone();
    let slots: BTreeMap<_, _> = bindings
        .iter()
        .map(|(&slot, &component)| (component, slot))
        .collect();
    let edited: BTreeMap<_, _> = drawing
        .components
        .iter()
        .map(|component| (component.id, component))
        .collect();
    if let Some(id) = slots.keys().find(|id| !edited.contains_key(*id)) {
        let reference = document
            .components
            .iter()
            .find(|part| part.id == *id)
            .map_or("a component", |part| part.reference.as_str());
        return Err(format!(
            "Removing {reference} from repeated sheet '{name}' requires changing all instances"
        ));
    }
    if let Some(part) = drawing
        .components
        .iter()
        .find(|part| !slots.contains_key(&part.id))
    {
        return Err(format!(
            "Adding {} to repeated sheet '{name}' requires changing all instances",
            part.reference,
        ));
    }
    if edited.len() != drawing.components.len() {
        return Err(format!(
            "Repeated sheet '{name}' contains a duplicate component"
        ));
    }

    let mut members = BTreeMap::new();
    for instance in instances.iter() {
        members.extend(
            instance
                .components
                .iter()
                .map(|(&slot, &component)| (component, slot)),
        );
    }
    for part in &mut document.components {
        let Some(slot) = members.get(&part.id) else {
            continue;
        };
        let Some(&source) = bindings.get(slot).and_then(|id| edited.get(id)) else {
            return Err(format!(
                "Sheet '{name}' does not bind every shared symbol slot exactly once"
            ));
        };
        if part.id == source.id {
            if part.part != source.part
                || part.pads != source.pads
                || part.off_board != source.off_board
            {
                return Err(format!(
                    "Changing the assembly binding of {} on repeated sheet '{name}' is unsupported",
                    part.reference
                ));
            }
            part.reference.clone_from(&source.reference);
        }
        part.at = source.at;
        part.rotation = source.rotation;
        part.mirror = source.mirror;
        // The bill of materials and fitting are the shared symbol's; the
        // position file stays each placement's own, set on its own page.
        part.fitting = crate::Fitting {
            exclude_from_position_files: if part.id == source.id {
                source.fitting.exclude_from_position_files
            } else {
                part.fitting.exclude_from_position_files
            },
            ..source.fitting.shared()
        };
        part.symbol.clone_from(&source.symbol);
        part.gates.clone_from(&source.gates);
        part.pin_functions.clone_from(&source.pin_functions);
        part.value.clone_from(&source.value);
        part.fields.clone_from(&source.fields);
    }
    for (&slot, pose) in &mut child.slots {
        let Some(&source) = bindings.get(&slot).and_then(|id| edited.get(id)) else {
            return Err(format!(
                "Sheet '{name}' does not bind every shared symbol slot exactly once"
            ));
        };
        pose.at = source.at;
        pose.rotation = source.rotation;
        pose.mirror = source.mirror;
        pose.fitting = source.fitting.shared();
    }

    apply_shared_ports(child, instances, &mut drawing)?;
    remap_terminals(&mut drawing, &slots, &name)?;
    child
        .global_labels
        .retain(|id| drawing.labels.iter().any(|label| label.id == *id));
    child.wires = drawing.wires;
    child.junctions = drawing.junctions;
    child.labels = drawing.labels;
    child.no_connects = drawing.no_connects;
    child.power_flags = drawing.power_flags;
    child.notes = drawing.notes;
    Ok(())
}

fn apply_shared_ports(
    child: &mut SharedChild,
    instances: &mut [ChildInstance],
    drawing: &mut Document,
) -> Result<(), String> {
    let port_ids: BTreeSet<_> = child.ports.iter().map(|port| port.id).collect();
    let mut renamed = BTreeMap::new();
    let mut moved = BTreeMap::new();
    child.ports.retain_mut(|port| {
        let Some(label) = drawing.labels.iter().find(|label| label.id == port.id) else {
            return false;
        };
        if port.name != label.name {
            renamed
                .entry(port.name.clone())
                .or_insert_with(BTreeSet::new)
                .insert(label.name.clone());
        }
        if port.at != label.at {
            moved.insert(port.at, label.at);
        }
        port.at = label.at;
        port.rotation = label.rotation;
        true
    });
    if let Some((name, _)) = renamed.iter().find(|(_, names)| names.len() != 1) {
        return Err(format!(
            "Conflicting names for shared hierarchical label '{name}'"
        ));
    }
    let names: BTreeSet<_> = child.ports.iter().map(|port| port.name.clone()).collect();
    for instance in instances.iter_mut() {
        instance.symbol.pins.retain(|pin| names.contains(&pin.name));
    }
    for port in child.ports.iter_mut().chain(
        instances
            .iter_mut()
            .flat_map(|instance| &mut instance.symbol.pins),
    ) {
        if let Some(name) = renamed.get(&port.name).and_then(|names| names.first()) {
            port.name.clone_from(name);
        }
    }
    drawing.labels.retain(|label| !port_ids.contains(&label.id));
    follow_moved_ports(&mut drawing.wires, &moved);
    Ok(())
}

fn remap_terminals(
    drawing: &mut Document,
    mapping: &BTreeMap<Uuid, Uuid>,
    sheet: &str,
) -> Result<(), String> {
    let terminals = drawing
        .wires
        .iter_mut()
        .flat_map(|wire| wire.start.iter_mut().chain(&mut wire.end))
        .chain(
            drawing
                .labels
                .iter_mut()
                .filter_map(|label| label.terminal.as_mut()),
        )
        .chain(&mut drawing.no_connects)
        .chain(&mut drawing.power_flags);
    for terminal in terminals {
        terminal.component = *mapping.get(&terminal.component).ok_or_else(|| {
            format!("Sheet '{sheet}' has an attachment to another sheet instance")
        })?;
    }
    Ok(())
}
