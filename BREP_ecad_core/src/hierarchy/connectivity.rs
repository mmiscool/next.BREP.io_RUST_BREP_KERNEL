use super::{Page, Port, terminal_key};
use crate::{Component, Document, Label, Net, NetPin, Netlist, Point, Uuid, Wire, on_segment};
use std::collections::{BTreeMap, BTreeSet};

type Node = (Page, Point);

struct Connectivity {
    nodes: BTreeMap<Node, usize>,
    parents: Vec<usize>,
}

impl Connectivity {
    fn new(nodes: BTreeSet<Node>) -> Self {
        let nodes: BTreeMap<_, _> = nodes
            .into_iter()
            .enumerate()
            .map(|(i, node)| (node, i))
            .collect();
        let parents = (0..nodes.len()).collect();
        Self { nodes, parents }
    }

    fn root(&self, mut node: usize) -> usize {
        while self.parents[node] != node {
            node = self.parents[node];
        }
        node
    }

    fn join(&mut self, a: Node, b: Node) {
        let a = self.root(self.nodes[&a]);
        let b = self.root(self.nodes[&b]);
        if a != b {
            self.parents[a.max(b)] = a.min(b);
        }
    }

    fn join_names<K: Ord>(&mut self, entries: impl IntoIterator<Item = (K, Node)>) {
        let mut names = BTreeMap::new();
        for (name, node) in entries {
            if let Some(other) = names.insert(name, node) {
                self.join(node, other);
            }
        }
    }

    fn wire(&mut self, page: Page, wire: &Wire) {
        let path = wire.points();
        let joined: Vec<_> = self
            .nodes
            .range((page, Point::new(i32::MIN, i32::MIN))..=(page, Point::new(i32::MAX, i32::MAX)))
            .filter_map(|(&(page, point), _)| {
                path.windows(2)
                    .any(|segment| on_segment(point, segment[0], segment[1]))
                    .then_some((page, point))
            })
            .collect();
        for node in joined {
            self.join((page, wire.a), node);
        }
    }
}

#[derive(PartialEq, Eq, PartialOrd, Ord)]
enum NamePriority {
    Global,
    Local(bool),
    HierarchicalPort,
    SheetPin,
}

fn add_pin(net: &mut Net, component: &Component, pin: &crate::Pin) {
    net.pins.push(NetPin {
        component_id: component.id,
        reference: component.reference.clone(),
        number: pin.number.clone(),
        electrical_type: pin.electrical_type.clone(),
    });
}

struct ChildCircuit<'a> {
    page: Page,
    name: &'a str,
    wires: &'a [Wire],
    labels: &'a [Label],
    junctions: &'a BTreeSet<Point>,
    globals: &'a BTreeSet<Uuid>,
    ports: &'a [Port],
    parent_pins: &'a [Port],
}

impl Document {
    pub(crate) fn hierarchical_netlist(&self, visible: Option<Page>) -> Netlist {
        let mut member_pages = BTreeMap::new();
        let children: Vec<_>;
        let root_globals;
        let imported_names;
        if let Some(hierarchy) = &self.hierarchy {
            let child = &hierarchy.child;
            member_pages.extend(child.components.iter().map(|id| (*id, Page::Child)));
            children = vec![ChildCircuit {
                page: Page::Child,
                name: &child.name,
                wires: &child.wires,
                labels: &child.labels,
                junctions: &child.junctions,
                globals: &child.global_labels,
                ports: &child.ports,
                parent_pins: &child.symbol.pins,
            }];
            root_globals = &hierarchy.root_global_labels;
            imported_names = &hierarchy.imported_net_names;
        } else {
            let hierarchy = self
                .repeated_hierarchy
                .as_ref()
                .expect("a hierarchical document");
            children = hierarchy
                .files()
                .flat_map(|(child, instances)| instances.iter().map(move |instance| (child, instance)))
                .map(|(child, instance)| {
                    let page = Page::Instance(instance.id);
                    member_pages.extend(instance.components.values().map(|id| (*id, page)));
                    ChildCircuit {
                        page,
                        name: &instance.name,
                        wires: &child.wires,
                        labels: &child.labels,
                        junctions: &child.junctions,
                        globals: &child.global_labels,
                        ports: &child.ports,
                        parent_pins: &instance.symbol.pins,
                    }
                })
                .collect();
            root_globals = &hierarchy.root_global_labels;
            imported_names = &hierarchy.imported_net_names;
        }
        let page_names: BTreeMap<_, _> = children
            .iter()
            .map(|child| (child.page, child.name))
            .collect();
        let scoped_name = |page: Page, name: &str| {
            if page == Page::Root {
                format!("/{name}")
            } else {
                format!("/{}/{name}", page_names[&page])
            }
        };
        let components: Vec<_> = self
            .components
            .iter()
            .filter(|component| self.on_board(component))
            .map(|component| {
                (
                    member_pages
                        .get(&component.id)
                        .copied()
                        .unwrap_or(Page::Root),
                    component,
                )
            })
            .collect();
        let wires: Vec<_> = self
            .wires
            .iter()
            .filter(|wire| !self.is_harness(wire))
            .map(|wire| (Page::Root, wire))
            .chain(
                children
                    .iter()
                    .flat_map(|child| child.wires.iter().map(|wire| (child.page, wire))),
            )
            .collect();
        let labels: Vec<_> = self
            .labels
            .iter()
            .map(|label| (Page::Root, label, root_globals.contains(&label.id)))
            .chain(children.iter().flat_map(|child| {
                child
                    .labels
                    .iter()
                    .map(|label| (child.page, label, child.globals.contains(&label.id)))
            }))
            .collect();
        let mut nodes = BTreeSet::new();
        nodes.extend(
            wires
                .iter()
                .flat_map(|&(page, wire)| [(page, wire.a), (page, wire.b)]),
        );
        nodes.extend(self.junctions.iter().map(|&at| (Page::Root, at)));
        nodes.extend(labels.iter().map(|&(page, label, _)| (page, label.at)));
        for child in &children {
            nodes.extend(child.junctions.iter().map(|&at| (child.page, at)));
            nodes.extend(child.parent_pins.iter().map(|pin| (Page::Root, pin.at)));
            nodes.extend(child.ports.iter().map(|port| (child.page, port.at)));
        }
        for (page, component) in &components {
            nodes.extend(
                component
                    .symbol
                    .pins
                    .iter()
                    .map(|pin| (*page, component.pin_at(pin))),
            );
        }
        let mut graph = Connectivity::new(nodes);
        for (page, wire) in wires {
            graph.wire(page, wire);
        }
        graph.join_names(
            labels
                .iter()
                .map(|&(page, label, _)| ((page, label.name.as_str()), (page, label.at)))
                .chain(children.iter().flat_map(|child| {
                    child
                        .ports
                        .iter()
                        .map(|port| ((child.page, port.name.as_str()), (child.page, port.at)))
                })),
        );
        graph.join_names(
            labels
                .iter()
                .filter(|(_, _, global)| *global)
                .map(|&(page, label, _)| (label.name.as_str(), (page, label.at))),
        );
        for child in &children {
            let pins: BTreeMap<_, _> = child
                .parent_pins
                .iter()
                .map(|port| (port.name.as_str(), port.at))
                .collect();
            for port in child.ports {
                if let Some(&at) = pins.get(port.name.as_str()) {
                    graph.join((Page::Root, at), (child.page, port.at));
                }
            }
        }

        let mut nets = BTreeMap::<usize, Net>::new();
        let mut names = BTreeMap::<usize, BTreeSet<(NamePriority, String)>>::new();
        let group = |page, at| graph.root(graph.nodes[&(page, at)]);
        for (&(page, point), &index) in &graph.nodes {
            let net = nets.entry(graph.root(index)).or_default();
            if visible.is_none_or(|visible| visible == page) {
                net.points.push(point);
            }
        }
        for (page, label, global) in labels {
            let priority = if global {
                NamePriority::Global
            } else {
                NamePriority::Local(page != Page::Root)
            };
            let id = group(page, label.at);
            let name = if global {
                label.name.clone()
            } else {
                scoped_name(page, &label.name)
            };
            nets.get_mut(&id).unwrap().labels.insert(name.clone());
            names.entry(id).or_default().insert((priority, name));
        }
        for child in &children {
            for port in child.ports {
                names
                    .entry(group(child.page, port.at))
                    .or_default()
                    .insert((
                        NamePriority::HierarchicalPort,
                        scoped_name(child.page, &port.name),
                    ));
            }
            for pin in child.parent_pins {
                names
                    .entry(group(Page::Root, pin.at))
                    .or_default()
                    .insert((NamePriority::SheetPin, scoped_name(Page::Root, &pin.name)));
            }
        }
        for (page, component) in components {
            for pin in &component.symbol.pins {
                let id = group(page, component.pin_at(pin));
                add_pin(nets.get_mut(&id).unwrap(), component, pin);
            }
        }

        let imported_names: BTreeMap<_, _> = imported_names
            .iter()
            .map(|binding| {
                (
                    binding
                        .terminals
                        .iter()
                        .map(terminal_key)
                        .collect::<Vec<_>>(),
                    binding.name.as_str(),
                )
            })
            .collect();
        let mut diagnostics = Vec::new();
        let nets = nets
            .into_iter()
            .enumerate()
            .filter_map(|(index, (id, mut net))| {
                if net.points.is_empty() {
                    return None;
                }
                net.name = names
                    .get(&id)
                    .and_then(|names| names.first())
                    .map(|(_, name)| name.clone())
                    .unwrap_or_else(|| {
                        let mut terminals: Vec<_> = net
                            .pins
                            .iter()
                            .map(|pin| (pin.component_id, pin.number.as_str()))
                            .collect();
                        terminals.sort_unstable();
                        imported_names
                            .get(&terminals)
                            .map_or_else(|| format!("N${}", index + 1), |name| (*name).to_owned())
                    });
                if net.pins.len() == 1 {
                    diagnostics.push(format!(
                        "{}.{} has no other connected pin",
                        net.pins[0].reference, net.pins[0].number
                    ));
                }
                if net
                    .pins
                    .iter()
                    .filter(|pin| pin.electrical_type == "output")
                    .count()
                    > 1
                {
                    diagnostics.push(format!("{}: multiple output pins", net.name));
                }
                Some(net)
            })
            .collect();
        Netlist {
            version: 1,
            nets,
            diagnostics,
            references: self.components.iter().map(|c| (c.id, c.reference.clone())).collect(),
            values: self.components.iter().map(|c| (c.id, c.value.clone())).collect(),
        }
    }
}
