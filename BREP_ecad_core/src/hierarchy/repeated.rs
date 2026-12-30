//! One shared child drawing and its direct instances in a PCB schematic.

use super::{ImportedNetName, Port, SheetSymbol, terminal_key};
use crate::{Component, Document, Label, Point, Terminal, Uuid, Wire};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub const DOCUMENT_VERSION: u32 = 9;
/// A repeated hierarchy whose child sheets come from more than one file. Only
/// such a document carries this version, so an older reader refuses it by
/// version instead of dropping the other files.
pub const MULTI_FILE_DOCUMENT_VERSION: u32 = 10;

mod page;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SymbolSlot {
    pub at: Point,
    pub rotation: u8,
    /// As [`crate::Component::mirror`]. Omitted when off.
    #[serde(default, skip_serializing_if = "crate::is_false")]
    pub mirror: bool,
    /// As [`crate::Component::fitting`], the part every placement shares
    /// ([`crate::Fitting::shared`]). Omitted when fitted as usual.
    #[serde(default, skip_serializing_if = "crate::Fitting::is_fitted")]
    pub fitting: crate::Fitting,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SharedChild {
    pub id: Uuid,
    /// Keys are template symbol UUIDs. Attachments on the shared drawing use
    /// these keys, while the document registry holds the physical components.
    pub slots: BTreeMap<Uuid, SymbolSlot>,
    pub wires: Vec<Wire>,
    pub junctions: BTreeSet<Point>,
    pub labels: Vec<Label>,
    pub global_labels: BTreeSet<Uuid>,
    pub ports: Vec<Port>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub no_connects: Vec<Terminal>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub power_flags: Vec<Terminal>,
    /// The shared drawing's notes, drawn on every sheet it is placed on
    /// ([`crate::note`]). Omitted when empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<crate::note::Note>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChildInstance {
    pub id: Uuid,
    pub name: String,
    pub page_number: String,
    pub symbol: SheetSymbol,
    /// Template slot ID to physical component ID for this instance.
    pub components: BTreeMap<Uuid, Uuid>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct RepeatedHierarchy {
    pub root: Uuid,
    pub root_global_labels: BTreeSet<Uuid>,
    pub child: SharedChild,
    pub instances: Vec<ChildInstance>,
    /// Direct child sheets drawn from other files, one entry per file. The
    /// first file is `child` with `instances`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub other_files: Vec<SheetFile>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub imported_net_names: Vec<ImportedNetName>,
}

/// One child schematic file and the root sheet symbols that place it.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetFile {
    pub child: SharedChild,
    pub instances: Vec<ChildInstance>,
}

impl RepeatedHierarchy {
    /// Every child file with the sheets that place it, the first file first.
    /// Whether a symbol slot of any shared drawing is not fitted as usual.
    pub fn has_fitting(&self) -> bool {
        self.files().any(|(child, _)| child.slots.values().any(|slot| !slot.fitting.is_fitted()))
    }

    /// Whether a symbol slot of any shared drawing is mirrored.
    pub fn has_mirror(&self) -> bool {
        self.files().any(|(child, _)| child.slots.values().any(|slot| slot.mirror))
    }
    pub fn files(&self) -> impl Iterator<Item = (&SharedChild, &[ChildInstance])> {
        std::iter::once((&self.child, self.instances.as_slice())).chain(
            self.other_files
                .iter()
                .map(|file| (&file.child, file.instances.as_slice())),
        )
    }

    pub(crate) fn files_mut(
        &mut self,
    ) -> impl Iterator<Item = (&mut SharedChild, &mut Vec<ChildInstance>)> {
        std::iter::once((&mut self.child, &mut self.instances)).chain(
            self.other_files
                .iter_mut()
                .map(|file| (&mut file.child, &mut file.instances)),
        )
    }

    /// Every child sheet instance across all files.
    pub fn all_instances(&self) -> impl Iterator<Item = &ChildInstance> {
        self.files().flat_map(|(_, instances)| instances)
    }

    pub(crate) fn all_instances_mut(&mut self) -> impl Iterator<Item = &mut ChildInstance> {
        self.files_mut().flat_map(|(_, instances)| instances.iter_mut())
    }

    /// The file drawn on an instance's page, with the instance.
    pub fn file_of(&self, instance: Uuid) -> Option<(&SharedChild, &ChildInstance)> {
        self.files().find_map(|(child, instances)| {
            Some((child, instances.iter().find(|sheet| sheet.id == instance)?))
        })
    }

    pub(crate) fn file_of_mut(
        &mut self,
        instance: Uuid,
    ) -> Option<(&mut SharedChild, &mut Vec<ChildInstance>)> {
        self.files_mut()
            .find(|(_, instances)| instances.iter().any(|sheet| sheet.id == instance))
    }

    /// True when the child sheets come from more than one file.
    pub fn is_multi_file(&self) -> bool {
        !self.other_files.is_empty()
    }
}

impl RepeatedHierarchy {
    pub(crate) fn validate(
        &self,
        document: &Document,
        ids: &mut BTreeSet<Uuid>,
        valid_point: impl Fn(Point) -> bool,
    ) -> Result<(), String> {
        if !self.is_multi_file() && self.instances.len() < 2 {
            return Err("A repeated child sheet needs at least two instances".into());
        }
        if self.files().any(|(_, instances)| instances.is_empty()) {
            return Err("A child sheet file has no sheet instance".into());
        }
        if !ids.insert(self.root) || self.root.is_nil() {
            return Err("Duplicate or empty shared schematic object ID".into());
        }
        let components: BTreeMap<_, _> = document
            .components
            .iter()
            .map(|part| (part.id, part))
            .collect();
        let mut occurrence_counts = BTreeMap::<_, usize>::new();
        for part in &document.components {
            if let Some(occurrence) = occurrence(part) {
                *occurrence_counts.entry(occurrence).or_default() += 1;
            }
        }
        let mut names = BTreeSet::new();
        let mut pages = BTreeSet::new();
        let mut members = BTreeSet::new();
        for (child, instances) in self.files() {
            let drawing_ids = std::iter::once(child.id)
                .chain(child.wires.iter().map(|wire| wire.id))
                .chain(child.labels.iter().map(|label| label.id));
            // Symbol slots and ports carry the KiCad file's own UUIDs, which a
            // copied child file repeats; they need only be unique in their file.
            let mut file_ids = BTreeSet::new();
            let file_local = child
                .slots
                .keys()
                .copied()
                .chain(child.ports.iter().map(|port| port.id));
            if drawing_ids
                .into_iter()
                .any(|id| id.is_nil() || !ids.insert(id))
                || file_local
                    .into_iter()
                    .any(|id| id.is_nil() || !file_ids.insert(id))
            {
                return Err("Duplicate or empty shared schematic object ID".into());
            }
            for port in &child.ports {
                if port.name.trim().is_empty() || !valid_point(port.at) || port.rotation > 3 {
                    return Err(format!("Invalid shared hierarchical label '{}'", port.name));
                }
            }
            let port_names: BTreeSet<_> =
                child.ports.iter().map(|port| port.name.as_str()).collect();
            let mut representative = BTreeMap::<Uuid, &Component>::new();
            for instance in instances {
                let name = instance.name.as_str();
                if name.trim().is_empty() || name.contains('/') || !names.insert(name) {
                    return Err(format!("Invalid or duplicate repeated sheet name '{name}'"));
                }
                if instance.page_number.trim().is_empty()
                    || !pages.insert(instance.page_number.as_str())
                {
                    return Err(format!(
                        "Sheet '{name}' has an invalid or duplicate page number"
                    ));
                }
                if std::iter::once(instance.id)
                    .chain(instance.symbol.pins.iter().map(|pin| pin.id))
                    .any(|id| id.is_nil() || !ids.insert(id))
                {
                    return Err(format!("Sheet '{name}' has a duplicate or empty object ID"));
                }
                instance.validate_symbol(&port_names, &valid_point)?;
                if !instance.components.keys().eq(child.slots.keys()) {
                    return Err(format!(
                        "Sheet '{name}' does not bind every shared symbol slot exactly once"
                    ));
                }
                for (slot, id) in &instance.components {
                    let component = components
                        .get(id)
                        .filter(|component| !component.off_board)
                        .ok_or_else(|| {
                            format!("Sheet '{name}' has no assembly component for slot {slot}")
                        })?;
                    if !members.insert(*id) {
                        return Err(format!(
                            "Sheet '{name}' reuses assembly component {}",
                            component.reference
                        ));
                    }
                    // A power symbol names a net and is no part: it fills its
                    // slot with no assembly occurrence, as it does on any sheet.
                    let power = component.symbol.power_net.is_some() && component.part.is_none();
                    if !power
                        && occurrence(component).and_then(|key| occurrence_counts.get(key))
                            != Some(&1)
                    {
                        return Err(format!(
                            "Sheet '{name}' needs a unique assembly occurrence for {}",
                            component.reference
                        ));
                    }
                    let pose = &child.slots[slot];
                    if component.at != pose.at
                        || component.rotation != pose.rotation
                        || component.mirror != pose.mirror
                        || component.fitting.shared() != pose.fitting
                    {
                        return Err(format!(
                            "Sheet '{name}' component {} differs from its shared schematic pose",
                            component.reference
                        ));
                    }
                    if let Some(other) = representative.insert(*slot, component)
                        && (component.symbol != other.symbol
                            || component.gates != other.gates
                            || component.pin_functions != other.pin_functions
                            || component.value != other.value
                            || component.fields != other.fields)
                    {
                        return Err(format!(
                            "Sheet '{name}' component {} differs from its shared symbol",
                            component.reference
                        ));
                    }
                }
            }
            child.validate_drawing(&representative, &valid_point)?;
        }

        let root_terminals = document
            .wires
            .iter()
            .filter(|wire| !document.is_harness(wire))
            .flat_map(|wire| wire.start.iter().chain(&wire.end))
            .chain(
                document
                    .labels
                    .iter()
                    .filter_map(|label| label.terminal.as_ref()),
            )
            .chain(&document.no_connects)
            .chain(&document.power_flags);
        if root_terminals
            .into_iter()
            .any(|terminal| members.contains(&terminal.component))
        {
            return Err("A root schematic attachment refers to a repeated child component".into());
        }
        if !self
            .root_global_labels
            .iter()
            .all(|id| document.labels.iter().any(|label| label.id == *id))
        {
            return Err("A root global label belongs to a different page".into());
        }

        let mut names = BTreeSet::new();
        let mut groups = BTreeSet::new();
        for binding in &self.imported_net_names {
            let group: Vec<_> = binding.terminals.iter().map(terminal_key).collect();
            if binding.name.trim().is_empty()
                || !names.insert(binding.name.as_str())
                || group.is_empty()
                || group.windows(2).any(|pair| pair[0] >= pair[1])
                || !groups.insert(group)
                || binding
                    .terminals
                    .iter()
                    .any(|terminal| document.terminal_position(terminal).is_none())
            {
                return Err(format!("Invalid imported net name '{}'", binding.name));
            }
        }
        Ok(())
    }
}

impl ChildInstance {
    fn validate_symbol(
        &self,
        ports: &BTreeSet<&str>,
        valid_point: &impl Fn(Point) -> bool,
    ) -> Result<(), String> {
        let name = &self.name;
        let SheetSymbol { min, max, pins } = &self.symbol;
        if !valid_point(*min) || !valid_point(*max) || min.x >= max.x || min.y >= max.y {
            return Err(format!("Sheet '{name}' has invalid symbol bounds"));
        }
        let mut names = BTreeSet::new();
        for pin in pins {
            let at = pin.at;
            let on_edge = ((at.x == min.x || at.x == max.x) && (min.y..=max.y).contains(&at.y))
                || ((at.y == min.y || at.y == max.y) && (min.x..=max.x).contains(&at.x));
            if !ports.contains(pin.name.as_str())
                || !on_edge
                || pin.rotation > 3
                || !names.insert(pin.name.as_str())
            {
                return Err(format!(
                    "Sheet '{name}' has an invalid, unmatched or duplicate pin '{}'",
                    pin.name
                ));
            }
        }
        if let Some(port) = ports.difference(&names).next() {
            return Err(format!(
                "Sheet '{name}' has no pin for shared hierarchical label '{port}'"
            ));
        }
        Ok(())
    }
}

impl SharedChild {
    fn validate_drawing(
        &self,
        slots: &BTreeMap<Uuid, &Component>,
        valid_point: &impl Fn(Point) -> bool,
    ) -> Result<(), String> {
        let point = |terminal: &Terminal| {
            let component = slots.get(&terminal.component)?;
            component
                .symbol
                .pins
                .iter()
                .find(|pin| pin.number == terminal.pin)
                .map(|pin| component.pin_at(pin))
        };
        for wire in &self.wires {
            let points = wire.points();
            if wire.harness
                || points.iter().any(|&p| !valid_point(p))
                || points
                    .windows(2)
                    .any(|p| p[0] == p[1] || (p[0].x != p[1].x && p[0].y != p[1].y))
            {
                return Err("Invalid shared child wire path".into());
            }
            for (end, at) in [(&wire.start, wire.a), (&wire.end, wire.b)] {
                if end
                    .as_ref()
                    .is_some_and(|terminal| point(terminal) != Some(at))
                {
                    return Err(
                        "Shared child wire terminal does not attach to its symbol slot".into(),
                    );
                }
            }
        }
        for label in &self.labels {
            if label.name.trim().is_empty()
                || label.rotation > 3
                || !valid_point(label.at)
                || label
                    .terminal
                    .as_ref()
                    .is_some_and(|terminal| point(terminal) != Some(label.at))
            {
                return Err(format!("Invalid shared child label '{}'", label.name));
            }
        }
        if self.junctions.iter().any(|&p| !valid_point(p)) {
            return Err("Invalid junction on the shared child sheet".into());
        }
        if !self
            .global_labels
            .iter()
            .all(|id| self.labels.iter().any(|label| label.id == *id))
        {
            return Err("A shared child global label belongs to a different page".into());
        }
        if self
            .no_connects
            .iter()
            .chain(&self.power_flags)
            .any(|terminal| point(terminal).is_none())
        {
            return Err("A shared child pin marker does not refer to a symbol slot".into());
        }
        Ok(())
    }
}

fn occurrence(component: &Component) -> Option<&str> {
    component
        .part
        .as_ref()?
        .instance
        .as_deref()
        .filter(|id| !id.trim().is_empty())
}

