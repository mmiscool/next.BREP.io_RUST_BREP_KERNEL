use super::{ChildSheetView, Hierarchy, Page, Port};
use crate::{Component, Document, DocumentKind, Label, Netlist, Point, Uuid};
use std::collections::{BTreeMap, BTreeSet};

impl Hierarchy {
    pub fn page_of(&self, component: Uuid) -> Page {
        if self.child.components.contains(&component) {
            Page::Child
        } else {
            Page::Root
        }
    }

    pub fn ports_on_page(&self, page: Page) -> &[Port] {
        match page {
            Page::Root => &self.child.symbol.pins,
            Page::Child => &self.child.ports,
            Page::Instance(_) => &[],
        }
    }

    fn ports_on_page_mut(&mut self, page: Page) -> &mut Vec<Port> {
        match page {
            Page::Root => &mut self.child.symbol.pins,
            Page::Child => &mut self.child.ports,
            Page::Instance(_) => unreachable!("a single child is edited by Page::Child"),
        }
    }
}

impl Document {
    pub fn schematic_hierarchy_root(&self) -> Option<Uuid> {
        self.hierarchy
            .as_ref()
            .map(|hierarchy| hierarchy.root)
            .or_else(|| {
                self.repeated_hierarchy
                    .as_ref()
                    .map(|hierarchy| hierarchy.root)
            })
    }

    pub fn schematic_children(&self) -> impl Iterator<Item = ChildSheetView<'_>> {
        self.hierarchy
            .iter()
            .map(|hierarchy| ChildSheetView {
                page: Page::Child,
                id: hierarchy.child.id,
                name: &hierarchy.child.name,
                page_number: &hierarchy.child.page_number,
                symbol: &hierarchy.child.symbol,
            })
            .chain(self.repeated_hierarchy.iter().flat_map(|hierarchy| {
                hierarchy.all_instances().map(|instance| ChildSheetView {
                    page: Page::Instance(instance.id),
                    id: instance.id,
                    name: &instance.name,
                    page_number: &instance.page_number,
                    symbol: &instance.symbol,
                })
            }))
    }

    pub(crate) fn component_page(&self, component: Uuid) -> Page {
        if let Some(hierarchy) = &self.hierarchy {
            return hierarchy.page_of(component);
        }
        self.repeated_hierarchy
            .iter()
            .flat_map(|hierarchy| hierarchy.all_instances())
            .find(|instance| instance.components.values().any(|id| *id == component))
            .map_or(Page::Root, |instance| Page::Instance(instance.id))
    }

    /// Complete terminal groups with the drawing points of the selected page.
    pub fn netlist_on_page(&self, page: Page) -> Netlist {
        if self.schematic_hierarchy_root().is_none() {
            return self.netlist();
        }
        if !self.zones.is_empty() {
            return self.without_zones().netlist_on_page(page);
        }
        self.hierarchical_netlist(Some(page))
    }

    /// The page-local schematic passed to the sheet canvas. The caller commits
    /// the resulting gesture back as part of the full PCB document.
    pub fn schematic_page(&self, page: Page) -> Option<Self> {
        if self.repeated_hierarchy.is_some() {
            return self.repeated_schematic_page(page);
        }
        let hierarchy = self.hierarchy.as_ref()?;
        if matches!(page, Page::Instance(_)) {
            return None;
        }
        let mut drawing = self.clone();
        drawing.hierarchy = None;
        drawing
            .components
            .retain(|component| hierarchy.page_of(component.id) == page);
        if page == Page::Child {
            let child = &hierarchy.child;
            drawing.kind = DocumentKind::Schematic;
            drawing.title = child.name.clone();
            drawing.wires = child.wires.clone();
            drawing.junctions = child.junctions.clone();
            drawing.labels = child.labels.clone();
            drawing.notes = child.notes.clone();
            drawing.zones.clear();
            drawing.board_zone = None;
        }
        drawing
            .no_connects
            .retain(|terminal| hierarchy.page_of(terminal.component) == page);
        drawing
            .power_flags
            .retain(|terminal| hierarchy.page_of(terminal.component) == page);
        drawing
            .labels
            .extend(hierarchy.ports_on_page(page).iter().map(port_label));
        drawing.replace_board(crate::board::Board::default());
        Some(drawing)
    }

    /// Apply a page gesture. Board ownership, other pages and occurrence IDs stay
    /// in the containing document.
    pub fn apply_schematic_page(
        &mut self,
        page: Page,
        mut drawing: Self,
        symbol_offset: Option<Point>,
    ) -> Result<(), String> {
        if self.repeated_hierarchy.is_some() {
            if symbol_offset.is_some() {
                return Err("Select the child sheet symbol to move".into());
            }
            return self.apply_repeated_page(page, drawing, None);
        }
        if matches!(page, Page::Instance(_)) {
            return Err("No repeated schematic instance on this page".into());
        }
        let mut updated = self.clone();
        let hierarchy = updated.hierarchy.as_mut().ok_or("No schematic hierarchy")?;
        let port_ids: BTreeSet<_> = hierarchy
            .ports_on_page(page)
            .iter()
            .map(|port| port.id)
            .collect();
        let mut renames = BTreeMap::new();
        let mut removed_names = BTreeSet::new();
        let mut moved_ports = BTreeMap::new();
        let ports = hierarchy.ports_on_page_mut(page);
        ports.retain_mut(|port| {
            let Some(label) = drawing.labels.iter().find(|label| label.id == port.id) else {
                removed_names.insert(port.name.clone());
                return false;
            };
            if label.name != port.name {
                renames.insert(port.name.clone(), label.name.clone());
            }
            if label.at != port.at {
                moved_ports.insert(port.at, label.at);
            }
            port.at = label.at;
            port.rotation = label.rotation;
            true
        });
        removed_names.retain(|name| !ports.iter().any(|port| port.name == *name));
        for ports in [&mut hierarchy.child.symbol.pins, &mut hierarchy.child.ports] {
            ports.retain(|port| !removed_names.contains(&port.name));
            for port in ports {
                if let Some(name) = renames.get(&port.name) {
                    port.name.clone_from(name);
                }
            }
        }
        if page == Page::Root
            && let Some(offset) = symbol_offset
        {
            hierarchy.child.symbol.min = hierarchy.child.symbol.min.offset(offset);
            hierarchy.child.symbol.max = hierarchy.child.symbol.max.offset(offset);
        }
        follow_moved_ports(&mut drawing.wires, &moved_ports);
        // The drawing ports are views of the boundary. The stored labels belong
        // to the circuit on that page.
        drawing.labels.retain(|label| !port_ids.contains(&label.id));

        let page_ids: BTreeSet<_> = drawing
            .components
            .iter()
            .map(|component| component.id)
            .collect();
        let other_ids: BTreeSet<_> = updated
            .components
            .iter()
            .filter(|component| hierarchy.page_of(component.id) != page)
            .map(|component| component.id)
            .collect();
        let order: Vec<_> = drawing
            .components
            .iter()
            .map(|component| component.id)
            .collect();
        let mut changed: BTreeMap<_, _> = drawing
            .components
            .into_iter()
            .map(|component| (component.id, component))
            .collect();
        let mut components: Vec<Component> = updated
            .components
            .into_iter()
            .filter_map(|component| {
                if hierarchy.page_of(component.id) == page {
                    changed.remove(&component.id)
                } else {
                    Some(component)
                }
            })
            .collect();
        components.extend(order.into_iter().filter_map(|id| changed.remove(&id)));
        let global_labels = match page {
            Page::Root => {
                updated.wires = drawing.wires;
                updated.junctions = drawing.junctions;
                updated.labels = drawing.labels;
                updated.notes = drawing.notes;
                (&mut hierarchy.root_global_labels, &updated.labels)
            }
            Page::Child => {
                hierarchy.child.components = page_ids;
                hierarchy.child.wires = drawing.wires;
                hierarchy.child.junctions = drawing.junctions;
                hierarchy.child.labels = drawing.labels;
                hierarchy.child.notes = drawing.notes;
                (&mut hierarchy.child.global_labels, &hierarchy.child.labels)
            }
            Page::Instance(_) => unreachable!("the repeated form was handled above"),
        };
        global_labels
            .0
            .retain(|id| global_labels.1.iter().any(|label| label.id == *id));
        updated.components = components;
        updated
            .no_connects
            .retain(|terminal| other_ids.contains(&terminal.component));
        updated.no_connects.extend(drawing.no_connects);
        updated
            .power_flags
            .retain(|terminal| other_ids.contains(&terminal.component));
        updated.power_flags.extend(drawing.power_flags);
        let component_ids: BTreeSet<_> = updated
            .components
            .iter()
            .map(|component| component.id)
            .collect();
        hierarchy.imported_net_names.retain(|binding| {
            binding
                .terminals
                .iter()
                .all(|terminal| component_ids.contains(&terminal.component))
        });
        updated
            .board
            .placements
            .retain(|placement| component_ids.contains(&placement.component));
        // A page edit can mirror the first part, or the last one back.
        updated.refresh_version();
        updated.validate()?;
        *self = updated;
        Ok(())
    }

    /// Commit a root-page gesture that moved one child sheet symbol.
    pub fn apply_schematic_sheet_move(
        &mut self,
        drawing: Self,
        page: Page,
        offset: Point,
    ) -> Result<(), String> {
        if self.repeated_hierarchy.is_some() {
            let Page::Instance(id) = page else {
                return Err("Select the repeated sheet symbol to move".into());
            };
            return self.apply_repeated_page(Page::Root, drawing, Some((id, offset)));
        }
        if page != Page::Child {
            return Err("Select the child sheet symbol to move".into());
        }
        self.apply_schematic_page(Page::Root, drawing, Some(offset))
    }
}

pub(super) fn port_label(port: &Port) -> Label {
    Label {
        id: port.id,
        name: port.name.clone(),
        at: port.at,
        rotation: port.rotation,
        flag: false,
        terminal: None,
    }
}

pub(super) fn follow_moved_ports(wires: &mut [crate::Wire], moved: &BTreeMap<Point, Point>) {
    for wire in wires {
        let a = if wire.start.is_none() {
            moved.get(&wire.a).copied()
        } else {
            None
        };
        let b = if wire.end.is_none() {
            moved.get(&wire.b).copied()
        } else {
            None
        };
        if a.is_some() || b.is_some() {
            wire.follow(a.unwrap_or(wire.a), b.unwrap_or(wire.b));
        }
    }
}
