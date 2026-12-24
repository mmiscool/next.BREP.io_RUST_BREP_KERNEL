//! The schematic pages and boundary of a PCB with one direct child sheet.

use crate::{Document, Label, Point, Terminal, Uuid, Wire};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

mod connectivity;
mod page;

pub mod repeated;

pub const DOCUMENT_VERSION: u32 = 8;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PortShape {
    Input,
    Output,
    Bidirectional,
    TriState,
    Passive,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Port {
    pub id: Uuid,
    pub name: String,
    pub at: Point,
    pub rotation: u8,
    pub shape: PortShape,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SheetSymbol {
    pub min: Point,
    pub max: Point,
    pub pins: Vec<Port>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ChildSheet {
    /// The sheet symbol's instance ID in the parent page.
    pub id: Uuid,
    pub name: String,
    pub page_number: String,
    pub symbol: SheetSymbol,
    /// Membership in the document-wide physical component registry.
    pub components: BTreeSet<Uuid>,
    pub wires: Vec<Wire>,
    pub junctions: BTreeSet<Point>,
    pub labels: Vec<Label>,
    pub global_labels: BTreeSet<Uuid>,
    pub ports: Vec<Port>,
    /// The child page's notes ([`crate::note`]). Omitted when empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<crate::note::Note>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImportedNetName {
    pub terminals: Vec<Terminal>,
    pub name: String,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Hierarchy {
    pub root: Uuid,
    pub root_global_labels: BTreeSet<Uuid>,
    pub child: ChildSheet,
    /// KiCad's generated name for an otherwise unnamed terminal group.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub imported_net_names: Vec<ImportedNetName>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord)]
pub enum Page {
    #[default]
    Root,
    Child,
    Instance(Uuid),
}

pub struct ChildSheetView<'a> {
    pub page: Page,
    pub id: Uuid,
    pub name: &'a str,
    pub page_number: &'a str,
    pub symbol: &'a SheetSymbol,
}

impl Hierarchy {
    pub(super) fn validate(
        &self,
        document: &Document,
        ids: &mut BTreeSet<Uuid>,
        valid_point: impl Fn(Point) -> bool,
    ) -> Result<(), String> {
        let child = &self.child;
        for id in std::iter::once(self.root)
            .chain(std::iter::once(child.id))
            .chain(child.symbol.pins.iter().map(|pin| pin.id))
            .chain(child.ports.iter().map(|port| port.id))
            .chain(child.wires.iter().map(|wire| wire.id))
            .chain(child.labels.iter().map(|label| label.id))
        {
            if id.is_nil() || !ids.insert(id) {
                return Err("Duplicate or empty schematic hierarchy object ID".into());
            }
        }

        let SheetSymbol { min, max, pins } = &child.symbol;
        if child.name.trim().is_empty()
            || child.page_number.trim().is_empty()
            || !valid_point(*min)
            || !valid_point(*max)
            || min.x >= max.x
            || min.y >= max.y
        {
            return Err("Invalid child sheet identity or bounds".into());
        }
        let mut names = BTreeSet::new();
        for pin in pins {
            let at = pin.at;
            let on_edge = ((at.x == min.x || at.x == max.x) && (min.y..=max.y).contains(&at.y))
                || ((at.y == min.y || at.y == max.y) && (min.x..=max.x).contains(&at.x));
            if pin.name.trim().is_empty()
                || !names.insert(pin.name.as_str())
                || pin.rotation > 3
                || !on_edge
            {
                return Err(format!("Invalid or duplicate sheet pin '{}'", pin.name));
            }
        }
        let mut port_names = BTreeSet::new();
        for port in &child.ports {
            if port.name.trim().is_empty() || !valid_point(port.at) || port.rotation > 3 {
                return Err(format!("Invalid hierarchical label '{}'", port.name));
            }
            if !names.contains(port.name.as_str()) {
                return Err(format!(
                    "Hierarchical label '{}' has no parent sheet pin",
                    port.name
                ));
            }
            port_names.insert(port.name.as_str());
        }
        if let Some(name) = names.difference(&port_names).next() {
            return Err(format!(
                "Sheet pin '{name}' has no child hierarchical label"
            ));
        }

        if !child.components.iter().all(|id| {
            document
                .components
                .iter()
                .any(|component| component.id == *id && !component.off_board)
        }) {
            return Err("Child sheet component is missing from the PCB assembly".into());
        }
        if !self
            .root_global_labels
            .iter()
            .all(|id| document.labels.iter().any(|label| label.id == *id))
            || !child
                .global_labels
                .iter()
                .all(|id| child.labels.iter().any(|label| label.id == *id))
        {
            return Err("Global label belongs to a different schematic page".into());
        }
        for wire in document
            .wires
            .iter()
            .filter(|wire| !document.is_harness(wire))
        {
            if wire
                .start
                .iter()
                .chain(&wire.end)
                .any(|terminal| child.components.contains(&terminal.component))
            {
                return Err("Root wire is attached to a child sheet component".into());
            }
        }
        if document.labels.iter().any(|label| {
            label
                .terminal
                .as_ref()
                .is_some_and(|terminal| child.components.contains(&terminal.component))
        }) {
            return Err("Root label is attached to a child sheet component".into());
        }
        for wire in &child.wires {
            let points = wire.points();
            if wire.harness
                || points.iter().any(|point| !valid_point(*point))
                || points.windows(2).any(|points| {
                    points[0] == points[1]
                        || (points[0].x != points[1].x && points[0].y != points[1].y)
                })
            {
                return Err("Invalid wire path on the child sheet".into());
            }
            for (terminal, point) in [(&wire.start, wire.a), (&wire.end, wire.b)] {
                if let Some(terminal) = terminal
                    && (!child.components.contains(&terminal.component)
                        || document.terminal_position(terminal) != Some(point))
                {
                    return Err("Child wire terminal must attach to a pin on its page".into());
                }
            }
        }
        for label in &child.labels {
            if label.name.trim().is_empty() || label.rotation > 3 || !valid_point(label.at) {
                return Err("Invalid label on the child sheet".into());
            }
            if let Some(terminal) = &label.terminal
                && (!child.components.contains(&terminal.component)
                    || document.terminal_position(terminal) != Some(label.at))
            {
                return Err("Child label terminal must attach to a pin on its page".into());
            }
        }
        if child.junctions.iter().any(|point| !valid_point(*point)) {
            return Err("Invalid junction on the child sheet".into());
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
                    .any(|terminal| terminal.component.is_nil() || terminal.pin.is_empty())
            {
                return Err(format!("Invalid imported net name '{}'", binding.name));
            }
        }
        Ok(())
    }
}

pub(crate) fn terminal_key(terminal: &Terminal) -> (Uuid, &str) {
    (terminal.component, &terminal.pin)
}

