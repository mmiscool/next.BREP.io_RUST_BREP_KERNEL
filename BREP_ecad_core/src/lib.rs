//! UI-independent schematic, wiring-diagram and board documents, KiCad import,
//! connectivity, rule checks, autorouting and fabrication output.
//!
//! [`Document`] is one sheet (schematic or wiring diagram, [`DocumentKind`]) with
//! its board; [`Document::netlist`] reads its connectivity and [`History`] keeps
//! undo/redo snapshots. Coordinates are integer micrometres ([`Point`]), +Y down.
//!
//! Modules:
//! - [`kicad`]: KiCad 9 symbol library and footprint import.
//! - [`kicad_git`]: shallow clones of KiCad's official libraries (runs `git`).
//! - [`erc`]: the electrical rule check.
//! - [`netlist`]: KiCad `.net` netlist export and read-back.
//! - [`board`]: PCB layout, connectivity and design rules.
//! - [`autoroute`]: the board autorouter.
//! - [`fabrication`]: Gerber X2, Excellon drill files, pick-and-place, BOM and a zip bundle.
//! - [`footprint`]: natural ordering of pad and pin labels.
//! - [`graphic`]: drawn geometry on a footprint's silkscreen, fabrication and courtyard layers.
//! - [`font`]: the silkscreen's stroke font.
//!
//! Object IDs are random version 4 UUIDs. On `wasm32-unknown-unknown` the randomness
//! comes from the host: enable the `uuid` crate's `js` feature or configure another
//! `getrandom` backend, or creating an object fails. See the README for an example.
pub mod pin_functions;
pub mod seat_check;
pub mod autoroute;
pub mod board;
pub mod erc;
pub mod fabrication;
pub mod font;
pub mod footprint;
pub mod graphic;
pub mod hierarchy;
pub mod kicad;
pub mod kicad_git;
pub mod netlist;
pub mod note;
pub mod part_fields;
pub mod sheet;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};
pub use uuid::Uuid;

/// Integer micrometres; positive Y points down on a schematic sheet.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct Point {
    pub x: i32,
    pub y: i32,
}
impl Point {
    pub const fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }
    pub fn offset(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y)
    }
    pub fn rotate(self, turns: u8) -> Self {
        match turns % 4 {
            1 => Self::new(-self.y, self.x),
            2 => Self::new(-self.x, -self.y),
            3 => Self::new(self.y, -self.x),
            _ => self,
        }
    }
    pub fn snapped(self) -> Self {
        Self::new(
            (self.x as f64 / 1270.).round() as i32 * 1270,
            (self.y as f64 / 1270.).round() as i32 * 1270,
        )
    }
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Graphic {
    Path(Vec<Point>),
    Circle { center: Point, radius: i32 },
    /// Text with its top-left corner at `at`, `size` tall, turned `angle`
    /// whole degrees counter-clockwise as seen about `at`. An unturned text
    /// writes no angle, so older files read unchanged.
    Text {
        at: Point,
        text: String,
        size: i32,
        #[serde(default, skip_serializing_if = "graphic::no_angle")]
        angle: i32,
    },
}
fn unit_is_unset(unit: &u32) -> bool {
    *unit == 0
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Pin {
    #[serde(default)]
    pub hidden: bool,
    /// The symbol UNIT this pin belongs to, 1-based, as KiCad tags one. `0`
    /// means unassigned and reads as unit 1. A BREP part maps one unit to one
    /// port group, so this is what says which connector a pin is on
    /// (`BREP_kernel/src/feature_pipeline/part_pins.rs`).
    ///
    /// Omitted when unset, so a SINGLE-UNIT symbol serializes exactly as it did
    /// before units existed. The editor compares its held symbol against the
    /// document's block byte for byte to know whether it is in step, and a
    /// field that always wrote itself would put every stored symbol out of step
    /// until it was saved again.
    #[serde(default, skip_serializing_if = "unit_is_unset")]
    pub unit: u32,
    /// The GATE this pin is drawn with, 1-based: one of the separately placed
    /// sections of a device, such as the two amplifiers and the power section of
    /// a dual op-amp (KiCad calls them units and a sheet names them `U1A`, `U1B`,
    /// …). `0` means the symbol is not split into gates.
    ///
    /// A gate is a DRAWING matter only. Every gate of a device is one package,
    /// one footprint and one port group, and a pin still binds by its number.
    /// That is what keeps it apart from [`Pin::unit`], which says which port
    /// GROUP (which connector) a pin is on: the LM358's pin 5 is on gate B and in
    /// the same group as pin 1. Omitted when unset, for the reason `unit` is.
    #[serde(default, skip_serializing_if = "unit_is_unset")]
    pub gate: u32,
    pub number: String,
    /// The pin's main name (`PA1`).
    pub name: String,
    /// The other functions the pin can serve (`I2C1_SDA`, `USART2_RTS`), as
    /// KiCad's `(alternate …)` lists them. Each placed component chooses one of
    /// these, or the main name, for each pin ([`Component::pin_functions`]).
    /// The choice is DOCUMENTARY: it is the name the sheet prints, and nothing
    /// electrical reads it — nets, ERC and the netlist keep binding by number
    /// and reading the main name and type. Omitted when empty, for the reason
    /// `unit` is.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub alternates: Vec<String>,
    pub electrical_type: String,
    pub at: Point,
    pub end: Point,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Symbol {
    #[serde(default)]
    pub unit_count: u32,
    #[serde(default)]
    pub properties: BTreeMap<String, String>,
    #[serde(default)]
    pub power_net: Option<String>,
    pub library_id: String,
    pub reference_prefix: String,
    pub description: String,
    pub graphics: Vec<Graphic>,
    pub pins: Vec<Pin>,
    /// The gate ([`Pin::gate`]) each of [`Symbol::graphics`] is drawn with, by
    /// index. A graphic past the end of this list, or tagged `0`, belongs to no
    /// gate and is drawn where the component itself is. Empty for a symbol not
    /// split into gates, and then omitted.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub graphic_gates: Vec<u32>,
    /// KiCad's symbol-level `(pin_names (hide yes))`: the pins keep their names,
    /// and the sheet does not print them. A connector's `Pin_1` … `Pin_4` or a
    /// resistor's `~` say nothing the pin number does not.
    #[serde(default, skip_serializing_if = "is_false")]
    pub hide_pin_names: bool,
    /// KiCad's symbol-level `(pin_numbers (hide yes))`, as a resistor or a
    /// capacitor carries it.
    #[serde(default, skip_serializing_if = "is_false")]
    pub hide_pin_numbers: bool,
}
pub(crate) fn is_false(value: &bool) -> bool {
    !*value
}
impl Symbol {
    /// The value a part placed from this symbol starts with: KiCad's `Value`
    /// property when the symbol carries one (`R`, `LM358`, `Conn_01x04`), else
    /// the part of its library id after the `:`, which is what every component
    /// was given before the property was read. The user's value (`10k`) is typed
    /// over it on the sheet; see [`Document::set_value`].
    pub fn default_value(&self) -> String {
        match self.properties.get("Value").map(|v| v.trim()).filter(|v| !v.is_empty()) {
            Some(value) => value.to_owned(),
            None => self.library_id.split(':').next_back().unwrap_or("").to_owned(),
        }
    }
    /// How many gates the symbol is split into; `0` or `1` is a symbol drawn
    /// whole.
    pub fn gate_count(&self) -> u32 {
        self.pins
            .iter()
            .map(|p| p.gate)
            .chain(self.graphic_gates.iter().copied())
            .max()
            .unwrap_or(0)
    }
    /// Bring a multi-unit symbol written by the KiCad import BEFORE gates
    /// existed up to the gate shape, as a fresh import would write it now.
    /// Returns whether it changed anything.
    ///
    /// That import put each KiCad unit into [`Pin::unit`], which is the PORT
    /// GROUP a pin binds into, set `unit_count` to the number of units, and
    /// wrote a `Unit N` caption after each unit's graphics. So an LM358 bound 3
    /// of its 8 pins and was placed as one block. It is recognised by exactly
    /// those captions: one `Graphic::Text { text: "Unit N", size: 1270 }` at
    /// `y == -15000` for every N in 1..=`unit_count`, in order, with every pin's
    /// unit in that range and no gate tagged yet. Nothing else wrote them, and
    /// a part split into connectors on purpose (two headers, `Pin::unit` 1 and
    /// 2) has no such captions and is left alone.
    ///
    /// Each unit becomes a gate: `Pin::gate` takes the unit and `Pin::unit`
    /// goes back to `0`, a graphic takes the gate of the caption that closes
    /// its run, the captions go (a sheet names each gate `U1A` itself), and
    /// `unit_count` becomes 1. Coordinates are not touched.
    pub fn migrate_legacy_units(&mut self) -> bool {
        let Some(captions) = self.legacy_unit_captions() else {
            return false;
        };
        let mut gates = Vec::with_capacity(self.graphics.len());
        let mut gate = 1;
        for (index, _) in self.graphics.iter().enumerate() {
            if captions.contains(&index) {
                gate += 1;
            } else {
                // Nothing the old import wrote follows the last caption; if
                // something does, it is drawn with the part, as before.
                gates.push(if gate <= self.unit_count { gate } else { 0 });
            }
        }
        let mut index = 0;
        self.graphics.retain(|_| {
            index += 1;
            !captions.contains(&(index - 1))
        });
        self.graphic_gates = gates;
        for pin in &mut self.pins {
            pin.gate = pin.unit;
            pin.unit = 0;
        }
        self.unit_count = 1;
        true
    }
    /// The indices of the `Unit 1` … `Unit N` captions of a symbol in the
    /// pre-gate import's shape ([`Symbol::migrate_legacy_units`]), or `None`
    /// when it is not in that shape.
    fn legacy_unit_captions(&self) -> Option<Vec<usize>> {
        let count = self.unit_count;
        if count < 2 || self.gate_count() > 0 {
            return None;
        }
        if !self.pins.iter().all(|p| (1..=count).contains(&p.unit)) {
            return None;
        }
        let captions: Vec<(usize, u32)> = self
            .graphics
            .iter()
            .enumerate()
            .filter_map(|(i, g)| match g {
                Graphic::Text { at, text, size, .. } if *size == 1270 && at.y == -15000 => text
                    .strip_prefix("Unit ")
                    .and_then(|n| n.parse::<u32>().ok())
                    .map(|n| (i, n)),
                _ => None,
            })
            .collect();
        let in_order = captions.iter().map(|&(_, n)| n).eq(1..=count);
        in_order.then(|| captions.into_iter().map(|(i, _)| i).collect())
    }
    /// The gate graphic `index` is drawn with; `0` for none.
    pub fn graphic_gate(&self, index: usize) -> u32 {
        self.graphic_gates.get(index).copied().unwrap_or(0)
    }
    /// The box gate `gate`'s pins and graphics span in symbol coordinates, or
    /// `None` when nothing is drawn with it.
    pub fn gate_extent(&self, gate: u32) -> Option<(Point, Point)> {
        let mut points = vec![];
        for pin in self.pins.iter().filter(|p| p.gate == gate) {
            points.extend([pin.at, pin.end]);
        }
        for (i, g) in self.graphics.iter().enumerate() {
            if self.graphic_gate(i) == gate {
                points.extend(graphic_points(g));
            }
        }
        extent(&points)
    }
}
/// The letter a sheet adds to a reference for gate `gate`: `A` for 1, `B` for
/// 2, …, `Z`, then `AA`, as KiCad names units.
pub fn gate_letter(gate: u32) -> String {
    let mut n = gate.max(1);
    let mut letters = vec![];
    while n > 0 {
        n -= 1;
        letters.push(char::from(b'A' + (n % 26) as u8));
        n /= 26;
    }
    letters.iter().rev().collect()
}
fn graphic_points(g: &Graphic) -> Vec<Point> {
    match g {
        Graphic::Path(path) => path.clone(),
        Graphic::Circle { center, radius } => vec![
            Point::new(center.x - radius, center.y - radius),
            Point::new(center.x + radius, center.y + radius),
        ],
        Graphic::Text { at, .. } => vec![*at],
    }
}
fn extent(points: &[Point]) -> Option<(Point, Point)> {
    let lo = Point::new(points.iter().map(|p| p.x).min()?, points.iter().map(|p| p.y).min()?);
    let hi = Point::new(points.iter().map(|p| p.x).max()?, points.iter().map(|p| p.y).max()?);
    Some((lo, hi))
}
/// The part a component was placed from: the host's key for that part, and the
/// signature of the version whose symbol and pads were copied. A host compares the
/// signature against the part as it stands now to find components to refresh.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
pub struct PartSource {
    /// Opaque native assembly occurrence identity, independent of its display label.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub instance: Option<String>,
    pub key: String,
    pub signature: String,
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Component {
    pub id: Uuid,
    /// The label this placed part goes by, such as `J1`. A host that keeps its own
    /// labels sets it with [`Document::set_reference`].
    pub reference: String,
    pub value: String,
    pub symbol: Symbol,
    pub at: Point,
    pub rotation: u8,
    /// Mirrored left to right in the symbol's own frame (x becomes -x), before
    /// the turn: with the four turns this gives all eight orientations, and a
    /// turn of a mirrored part still turns it a quarter counter-clockwise.
    /// KiCad's `(mirror x)` and `(mirror y)` are each this with a turn. A
    /// document holding one is version [`MIRROR_DOCUMENT_VERSION`]. Omitted when
    /// off, so every other document reads and writes as it did.
    #[serde(default, skip_serializing_if = "is_false")]
    pub mirror: bool,
    /// The part this was placed from, absent for a component drawn without one.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub part: Option<PartSource>,
    /// The part's board pads, copied when it was placed.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pads: Option<board::Footprint>,
    /// On a [`DocumentKind::Sheet`] only: the part is OFF the board, outside its
    /// zone (a fan, a panel switch). It takes harness wires and no nets, and the
    /// board does not seat it. Never set on a schematic or a wiring diagram, whose
    /// kind says it ([`Document::on_board`]).
    #[serde(default, skip_serializing_if = "is_false")]
    pub off_board: bool,
    /// Where each gate of a symbol split into gates ([`Pin::gate`]) sits on the
    /// sheet, one entry per gate: each is moved and turned on its own and named
    /// by the reference and its letter (`U1A`), while the component stays ONE
    /// part with one reference, one set of pads and one board placement. Empty,
    /// and omitted, for a symbol drawn whole.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub gates: Vec<GatePlacement>,
    /// The function chosen for each pin that serves more than one, by pin
    /// number: one of that pin's [`Pin::alternates`]. A pin not listed, or one
    /// whose chosen name its symbol no longer offers, goes by its main name
    /// ([`Component::pin_label`]). Kept here and not in the symbol copy,
    /// which a part refresh replaces. Omitted when empty.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub pin_functions: BTreeMap<String, String>,
    /// Whether the part is bought and fitted ([`Fitting`]). Omitted when it is
    /// both, as every part was before.
    #[serde(default, skip_serializing_if = "Fitting::is_fitted")]
    pub fitting: Fitting,
    /// The part's own fields as its schematic symbol holds them, by name: a
    /// manufacturer, a part number, a rating. One left blank says nothing,
    /// whatever its library definition ([`Symbol::properties`]) says. What a
    /// part's fields come to is [`Document::part_fields`]. A document holding
    /// one is version [`part_fields::PART_FIELDS_DOCUMENT_VERSION`]. Omitted
    /// when there are none.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub fields: BTreeMap<String, String>,
}
/// What the outputs do with a part that stays on the board, as KiCad's
/// symbol and footprint attributes say it: left out of the bill of materials
/// (`in_bom no`), left unfitted (`dnp yes`, listed in the bill of materials as
/// DNP), or left out of the position file (`exclude_from_pos_files`). The part
/// keeps its place, pads and copper either way. A document holding one is
/// version [`FITTING_DOCUMENT_VERSION`].
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Fitting {
    #[serde(default, skip_serializing_if = "is_false")]
    pub exclude_from_bom: bool,
    #[serde(default, skip_serializing_if = "is_false")]
    pub do_not_populate: bool,
    #[serde(default, skip_serializing_if = "is_false")]
    pub exclude_from_position_files: bool,
}
impl Fitting {
    /// Bought, fitted and placed: what a part is unless told otherwise.
    pub fn is_fitted(&self) -> bool {
        *self == Self::default()
    }
    /// What every placement of one symbol on a shared sheet has alike, as
    /// KiCad keeps it on the symbol: the bill of materials and fitting. The
    /// position file follows each placement's own footprint.
    pub fn shared(self) -> Self {
        Self { exclude_from_position_files: false, ..self }
    }
}
/// Format version of any document holding a part that is not fitted as usual
/// ([`Fitting`]): newer than every other, so earlier builds refuse it instead
/// of putting the part in a bill of materials.
pub const FITTING_DOCUMENT_VERSION: u32 = 13;
/// One gate of a component on the sheet: the gate's geometry, taken about
/// `pivot` in symbol coordinates, turned by `rotation` quarter turns and put
/// at `at`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct GatePlacement {
    pub gate: u32,
    pub pivot: Point,
    pub at: Point,
    #[serde(default)]
    pub rotation: u8,
    /// This gate has the opposite reflection to the component's default.
    #[serde(default, skip_serializing_if = "is_false")]
    pub reverse_mirror: bool,
}
impl Component {
    /// Whether this is a part with a value of its own: not a power symbol or flag
    /// (a `#` reference, as KiCad's `#PWR` and `#FLG`, which name a net and are left
    /// out of the netlist and the BOM), and not a pinless placeholder.
    pub fn is_valued_part(&self) -> bool {
        self.symbol.power_net.is_none() && !self.reference.starts_with('#') && !self.symbol.pins.is_empty()
    }
    pub fn transform(&self, p: Point) -> Point {
        self.mirrored(p).rotate(self.rotation).offset(self.at)
    }
    /// A symbol-frame vector as this component's mirror leaves it.
    fn mirrored(&self, p: Point) -> Point {
        if self.mirror { Point::new(-p.x, p.y) } else { p }
    }
    /// Where a symbol point drawn with gate `gate` lands on the sheet: through
    /// that gate's own placement when the component has one, else through the
    /// component's.
    pub fn gate_transform(&self, gate: u32, p: Point) -> Point {
        match self.gate(gate) {
            Some(g) => {
                let offset = Point::new(p.x - g.pivot.x, p.y - g.pivot.y);
                let offset = if self.mirror ^ g.reverse_mirror {
                    Point::new(-offset.x, offset.y)
                } else {
                    offset
                };
                offset.rotate(g.rotation).offset(g.at)
            }
            None => self.transform(p),
        }
    }
    /// The placement of gate `gate`, when the component places its gates apart.
    pub fn gate(&self, gate: u32) -> Option<&GatePlacement> {
        (gate > 0).then(|| self.gates.iter().find(|g| g.gate == gate)).flatten()
    }
    /// A pin's terminal on the sheet.
    pub fn pin_at(&self, pin: &Pin) -> Point {
        self.gate_transform(pin.gate, pin.at)
    }
    /// A pin's body end on the sheet.
    pub fn pin_end(&self, pin: &Pin) -> Point {
        self.gate_transform(pin.gate, pin.end)
    }
    /// Where a point of graphic `index` lands on the sheet.
    pub fn graphic_transform(&self, index: usize, p: Point) -> Point {
        self.gate_transform(self.symbol.graphic_gate(index), p)
    }
    /// The name a gate goes by on the sheet: `U1A` for gate 1 of `U1`; the
    /// reference alone for a component drawn whole.
    pub fn gate_reference(&self, gate: u32) -> String {
        if self.gates.is_empty() || gate == 0 {
            self.reference.clone()
        } else {
            format!("{}{}", self.reference, gate_letter(gate))
        }
    }
    /// The boxes the component covers on the sheet, one for each gate placed
    /// apart, else one for the whole symbol.
    pub fn sheet_boxes(&self) -> Vec<(u32, Point, Point)> {
        let gates: Vec<u32> = if self.gates.is_empty() {
            vec![0]
        } else {
            self.gates.iter().map(|g| g.gate).collect()
        };
        gates
            .into_iter()
            .map(|gate| {
                let mut points = vec![];
                for pin in &self.symbol.pins {
                    if self.gates.is_empty() || pin.gate == gate {
                        points.extend([self.pin_at(pin), self.pin_end(pin)]);
                    }
                }
                for (i, g) in self.symbol.graphics.iter().enumerate() {
                    if self.gates.is_empty() || self.symbol.graphic_gate(i) == gate {
                        points.extend(graphic_points(g).into_iter().map(|p| self.graphic_transform(i, p)));
                    }
                }
                let at = self.gate(gate).map_or(self.at, |g| g.at);
                points.push(at);
                let (lo, hi) = extent(&points).unwrap_or((at, at));
                (gate, lo, hi)
            })
            .collect()
    }
    /// Give the component one [`GatePlacement`] per gate of its symbol, keeping
    /// those it has. A new gate starts exactly where the symbol drawn whole puts
    /// it, so splitting moves nothing; a symbol drawn whole has none.
    pub fn sync_gates(&mut self) {
        let count = self.symbol.gate_count();
        if count <= 1 {
            self.gates.clear();
            return;
        }
        self.gates.retain(|g| (1..=count).contains(&g.gate));
        for gate in 1..=count {
            if self.gates.iter().any(|g| g.gate == gate) {
                continue;
            }
            let Some((lo, hi)) = self.symbol.gate_extent(gate) else {
                continue;
            };
            let pivot = Point::new((lo.x + hi.x) / 2, (lo.y + hi.y) / 2).snapped();
            self.gates.push(GatePlacement {
                gate,
                pivot,
                at: self.transform(pivot),
                rotation: self.rotation,
                reverse_mirror: false,
            });
        }
        self.gates.sort_by_key(|g| g.gate);
    }
}
/// A stable reference to a component terminal, independent of drawing position.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Terminal {
    pub component: Uuid,
    pub pin: String,
}
/// Interactive connection targets. Junctions use their exact sheet coordinates.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum ConnectionTarget {
    Terminal(Terminal),
    Junction(Point),
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Wire {
    pub id: Uuid,
    pub a: Point,
    pub b: Point,
    #[serde(default)]
    pub bends: Vec<Point>,
    #[serde(default)]
    pub start: Option<Terminal>,
    #[serde(default)]
    pub end: Option<Terminal>,
    /// Wiring diagrams only: the connection's identifier in the connection list.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub connection_id: String,
    /// Wiring diagrams only: stock part number of the wire or cable.
    #[serde(default, skip_serializing_if = "String::is_empty")]
    pub stock_part_number: String,
    /// On a [`DocumentKind::Sheet`] only: a HARNESS wire, joining two pins point to
    /// point, rather than a net. Never set on a schematic or a wiring diagram, whose
    /// kind says it ([`Document::is_harness`]).
    #[serde(default, skip_serializing_if = "is_false")]
    pub harness: bool,
}
impl Wire {
    pub fn new(a: Point, b: Point) -> Self {
        Self {
            id: Uuid::new_v4(),
            a,
            b,
            bends: vec![],
            start: None,
            end: None,
            connection_id: String::new(),
            stock_part_number: String::new(),
            harness: false,
        }
    }
    pub fn points(&self) -> Vec<Point> {
        std::iter::once(self.a)
            .chain(self.bends.iter().copied())
            .chain(std::iter::once(self.b))
            .collect()
    }
    pub fn set_points(&mut self, points: Vec<Point>) {
        let mut clean: Vec<Point> = vec![];
        for p in points {
            if clean.last() == Some(&p) {
                continue;
            }
            while clean.len() >= 2 {
                let a = clean[clean.len() - 2];
                let b = clean[clean.len() - 1];
                if (a.x == b.x && b.x == p.x) || (a.y == b.y && b.y == p.y) {
                    clean.pop();
                } else {
                    break;
                }
            }
            clean.push(p);
        }
        if clean.len() >= 2 {
            self.a = clean[0];
            self.b = *clean.last().unwrap();
            self.bends = clean[1..clean.len() - 1].to_vec();
        }
    }
    /// Move a segment perpendicular to itself. Outer terminals remain fixed.
    pub fn slide_segment(&mut self, index: usize, delta: Point) {
        let mut points = self.points();
        if index + 1 >= points.len() {
            return;
        }
        let a = points[index];
        let b = points[index + 1];
        let shift = if a.y == b.y {
            Point::new(0, delta.y)
        } else {
            Point::new(delta.x, 0)
        };
        if shift == Point::default() {
            return;
        }
        let moved_a = a.offset(shift);
        let moved_b = b.offset(shift);
        if index == 0 {
            points.insert(1, moved_a);
            points[2] = moved_b;
            if points.len() == 3 {
                points.push(b);
            }
        } else if index + 1 == points.len() - 1 {
            points[index] = moved_a;
            points.insert(index + 1, moved_b);
        } else {
            points[index] = moved_a;
            points[index + 1] = moved_b;
        }
        self.set_points(points);
    }
    /// Insert an offset in the middle of the selected segment.
    pub fn add_jog(&mut self, index: usize) {
        let mut points = self.points();
        if index + 1 >= points.len() {
            return;
        }
        let a = points[index];
        let b = points[index + 1];
        let p = Point::new(a.x + (b.x - a.x) / 3, a.y + (b.y - a.y) / 3);
        let q = Point::new(a.x + 2 * (b.x - a.x) / 3, a.y + 2 * (b.y - a.y) / 3);
        if a == p || p == q || q == b {
            return;
        }
        let offset = if a.y == b.y {
            Point::new(0, 2540)
        } else {
            Point::new(2540, 0)
        };
        points.splice(
            index + 1..index + 1,
            [p, p.offset(offset), q.offset(offset), q],
        );
        self.set_points(points);
    }
    pub fn removable_jog(&self, near: usize) -> Option<usize> {
        self.points()
            .windows(4)
            .enumerate()
            .filter(|(_, p)| p[0] != p[3] && (p[0].x == p[3].x || p[0].y == p[3].y))
            .min_by_key(|(i, _)| (i + 1).abs_diff(near))
            .map(|(i, _)| i)
    }
    pub fn remove_jog(&mut self, near: usize) {
        if let Some(i) = self.removable_jog(near) {
            let mut p = self.points();
            p.drain(i + 1..i + 3);
            self.set_points(p);
        }
    }
    fn follow_start(&mut self, at: Point) {
        if at == self.a {
            return;
        }
        let mut points = self.points();
        let horizontal = points[0].y == points[1].y;
        points[0] = at;
        if points.len() == 2 {
            let b = points[1];
            let bend = if horizontal {
                Point::new(b.x, at.y)
            } else {
                Point::new(at.x, b.y)
            };
            points.insert(1, bend);
        } else if horizontal {
            points[1].y = at.y;
        } else {
            points[1].x = at.x;
        }
        self.set_points(points);
    }
    pub fn follow(&mut self, a: Point, b: Point) {
        if a == b {
            self.set_points(vec![
                a,
                a.offset(Point::new(2540, 0)),
                a.offset(Point::new(2540, 2540)),
                a.offset(Point::new(0, 2540)),
                b,
            ]);
            return;
        }
        self.follow_start(a);
        let mut points = self.points();
        points.reverse();
        self.set_points(points);
        self.follow_start(b);
        let mut points = self.points();
        points.reverse();
        self.set_points(points);
    }
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Label {
    #[serde(default)]
    pub flag: bool,
    #[serde(default)]
    pub rotation: u8,
    #[serde(default)]
    pub terminal: Option<Terminal>,
    pub id: Uuid,
    pub name: String,
    pub at: Point,
}
/// What a document is drawn for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub enum DocumentKind {
    /// Wires, junctions, and labels form nets, which the board is laid out from.
    #[default]
    Schematic,
    /// Point-to-point connections without nets: every wire joins two symbol pins, each
    /// pin takes at most one wire, and the output is a connection list.
    Wiring,
    /// One assembly's sheet: a board's schematic and the harness wiring round it, as
    /// a host edits them together ([`sheet`]). Parts are on the board or off it
    /// ([`Component::off_board`]), and wires are nets or harness wires
    /// ([`Wire::harness`]). A host stores it split, as a schematic and a wiring
    /// diagram ([`Document::split_sheet`]).
    Sheet,
}
impl DocumentKind {
    fn is_schematic(&self) -> bool {
        *self == Self::Schematic
    }
}
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Document {
    pub version: u32,
    #[serde(default, skip_serializing_if = "DocumentKind::is_schematic")]
    pub kind: DocumentKind,
    pub title: String,
    pub components: Vec<Component>,
    pub wires: Vec<Wire>,
    pub junctions: BTreeSet<Point>,
    pub labels: Vec<Label>,
    /// Physical layout. Absent in version 1-3 documents.
    #[serde(default)]
    pub board: board::Board,
    /// Pins the user marked as meant to be left open: the electrical rule check
    /// ([`Document::erc`]) does not ask for them to be connected. Omitted when
    /// empty, so a document without markers reads as it did before they existed.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub no_connects: Vec<Terminal>,
    /// Pins carrying a power flag, KiCad's PWR_FLAG: the net they are on is driven
    /// from off the sheet, so its power inputs are not reported undriven.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub power_flags: Vec<Terminal>,
    /// A wiring diagram kept beside a board's schematic only: where, in this
    /// diagram's coordinates, the board's schematic origin sits when the two are
    /// drawn as one sheet ([`sheet`]). Absent until the diagram is first written
    /// from a sheet, so every older diagram reads and writes as it did.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub board_zone: Option<Point>,
    /// The boards of their own this assembly places (sub-board zones, [`sheet`]). A
    /// wiring diagram stores where each one's schematic is drawn on the sheet, by
    /// occurrence, once it has been written from a sheet; a sheet holds each one with
    /// its parts and nets, read-only. Never on a schematic.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub zones: Vec<sheet::SheetZone>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub hierarchy: Option<hierarchy::Hierarchy>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub repeated_hierarchy: Option<hierarchy::repeated::RepeatedHierarchy>,
    /// Free text and lines on the (root) page ([`note`]). A child sheet keeps
    /// its own. Omitted when empty.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<note::Note>,
    /// The sheet is one BREP drew from a KiCad board opened without its
    /// schematic: a box symbol per part and a net label on every connected
    /// pin. Its title says so, and a KiCad export writes no schematic for it,
    /// which KiCad and the user would take for a real one. Omitted when false.
    #[serde(default, skip_serializing_if = "is_false")]
    pub generated_sheet: bool,
}
/// The format version of a document whose sheet BREP drew from a board
/// ([`Document::generated_sheet`]), so an earlier build, which would export
/// the drawn sheet as a KiCad schematic, refuses it.
pub const GENERATED_SHEET_DOCUMENT_VERSION: u32 = 22;
/// Current document format version.
pub const DOCUMENT_VERSION: u32 = 4;
/// The newest document version this build reads. A version added later is
/// returned first by [`Document::expected_version`], under this name.
pub const NEWEST_DOCUMENT_VERSION: u32 = board::kept::KEPT_DOCUMENT_VERSION;
/// Format version of wiring diagrams. It is newer than a schematic's so that earlier
/// builds refuse a wiring diagram instead of opening it as a schematic.
pub const WIRING_DOCUMENT_VERSION: u32 = 5;
/// Format version of any document holding a mirrored component
/// ([`Component::mirror`]): newer than every other, so earlier builds refuse it
/// instead of drawing its mirrored parts unmirrored.
pub const MIRROR_DOCUMENT_VERSION: u32 = 11;
/// Boards with explicit pour priority, manufacturing minimums, or rule areas.
pub const BOARD_CONSTRAINTS_DOCUMENT_VERSION: u32 = 14;
/// A document whose footprints keep files inside the board file (KiCad's
/// embedded 3D models): [`board::Footprint::embedded`] and
/// [`board::Board::embedded_files`].
pub const EMBEDDED_FILES_DOCUMENT_VERSION: u32 = 15;
/// A gate can reflect independently of the other drawings of its part.
pub const GATE_MIRROR_DOCUMENT_VERSION: u32 = 16;
impl Default for Document {
    fn default() -> Self {
        Self {
            version: DOCUMENT_VERSION,
            kind: DocumentKind::Schematic,
            title: "Untitled schematic".into(),
            components: vec![],
            wires: vec![],
            junctions: BTreeSet::new(),
            labels: vec![],
            board: board::Board::default(),
            no_connects: vec![],
            power_flags: vec![],
            board_zone: None,
            zones: vec![],
            hierarchy: None,
            repeated_hierarchy: None,
            notes: vec![],
            generated_sheet: false,
        }
    }
}
/// One row of a wiring diagram's connection list.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Connection {
    pub connection_id: String,
    pub from_ref_des: String,
    pub from_port: String,
    pub to_ref_des: String,
    pub to_port: String,
    pub stock_part_number: String,
}
impl Document {
    /// An empty document of the given kind.
    pub fn new(kind: DocumentKind) -> Self {
        match kind {
            DocumentKind::Schematic => Self::default(),
            DocumentKind::Wiring => Self {
                version: WIRING_DOCUMENT_VERSION,
                kind,
                title: "Untitled wiring diagram".into(),
                ..Self::default()
            },
            DocumentKind::Sheet => Self {
                version: sheet::SHEET_DOCUMENT_VERSION,
                kind,
                title: "Untitled sheet".into(),
                ..Self::default()
            },
        }
    }
    /// Put a symbol on the sheet with NO part and NO assembly occurrence behind it.
    ///
    /// A BREP sheet is one view of an assembly: every valued component on it is an
    /// assembly component, and the one way to put one down is
    /// [`Document::place_assembly_component`], after the part has been added to the
    /// assembly. This primitive is left public for the two things that are NOT
    /// assembly components — a power symbol, which names a net
    /// ([`Document::place_power_symbol`]), and an editor's preview sheet — and for
    /// tests that build a sheet shape directly. No editor door reaches it for a
    /// valued part: a saved component with a part and no occurrence is the LEGACY
    /// shape, which the host binds to an assembly component on open.
    pub fn place_unbound(&mut self, mut symbol: Symbol, at: Point, rotation: u8) -> Uuid {
        // A part saved before gates existed places as gates too.
        symbol.migrate_legacy_units();
        let mut n = 1;
        while self
            .components
            .iter()
            .any(|c| c.reference == format!("{}{n}", symbol.reference_prefix))
        {
            n += 1;
        }
        let id = Uuid::new_v4();
        self.components.push(Component {
            id,
            reference: format!("{}{n}", symbol.reference_prefix),
            value: symbol.default_value(),
            symbol,
            at,
            rotation: rotation % 4,
            mirror: false,
            fitting: Default::default(),
            fields: Default::default(),
            part: None,
            pads: None,
            gates: vec![],
            pin_functions: Default::default(),
            off_board: false,
        });
        self.components.last_mut().unwrap().sync_gates();
        let flags: Vec<_> = self
            .components
            .last()
            .unwrap()
            .symbol
            .pins
            .iter()
            .filter_map(|p| {
                let symbol = &self.components.last().unwrap().symbol;
                symbol
                    .power_net
                    .clone()
                    .or_else(|| {
                        (p.hidden && p.electrical_type == "power_in" && p.name != "~")
                            .then(|| p.name.clone())
                    })
                    .map(|name| (p.number.clone(), name))
            })
            .collect();
        for (pin, name) in flags {
            let _ = self.set_net_flag(Terminal { component: id, pin }, &name);
        }
        id
    }
    /// Put a power symbol on the sheet: a `#PWR` symbol that names a net
    /// ([`Symbol::power_net`]) and is no part — it has no footprint, no BOM line
    /// and no assembly occurrence. Refused for any other symbol: a valued part
    /// goes on a sheet through [`Document::place_assembly_component`] alone.
    pub fn place_power_symbol(&mut self, symbol: Symbol, at: Point, rotation: u8) -> Result<Uuid, String> {
        if symbol.power_net.is_none() {
            return Err(format!(
                "{} is not a power symbol: a part goes on the sheet as an assembly component, \
                 added with Add component",
                symbol.library_id
            ));
        }
        Ok(self.place_unbound(symbol, at, rotation))
    }
    /// Place an ASSEMBLY COMPONENT on the sheet. `occurrence` is the assembly
    /// occurrence the component IS (`ACOMP3`, or `ACOMP7:ACOMP1` for a device
    /// inside a sub-assembly): the symbol and pads of its part are copied into
    /// the document, and the component records the occurrence with the part's
    /// key and version (`part.key`, `part.signature`; `part.instance` is
    /// overwritten with `occurrence`). `reference` is the label the host gives
    /// it — its reference designator — or the next free one when it has none.
    ///
    /// This is the ONE way a valued component reaches a sheet. It takes the
    /// occurrence as a required argument so that a sheet component without an
    /// assembly component behind it cannot be written: a board is an assembly,
    /// and its footprints are the assembly's components seen from above. An
    /// occurrence already on the sheet is refused — one component per occurrence.
    pub fn place_assembly_component(
        &mut self,
        occurrence: &str,
        mut part: PartSource,
        symbol: Symbol,
        pads: Option<board::Footprint>,
        reference: Option<String>,
        at: Point,
        rotation: u8,
    ) -> Result<Uuid, String> {
        let occurrence = occurrence.trim();
        if occurrence.is_empty() {
            return Err("A sheet component is an assembly component: add the part to the assembly first".into());
        }
        if self.components.iter().any(|c| c.part.as_ref().and_then(|p| p.instance.as_deref()) == Some(occurrence)) {
            return Err("This native assembly instance is already placed".into());
        }
        // A power symbol names a net; it has no footprint, no BOM line and no
        // part, so it can never carry a part source or an occurrence.
        if let Some(net) = &symbol.power_net {
            return Err(format!(
                "{} is a power symbol for net {net}: it names a net and is no assembly component",
                symbol.library_id
            ));
        }
        part.instance = Some(occurrence.to_owned());
        let id = self.place_unbound(symbol, at, rotation);
        if let Some(reference) = reference {
            self.set_reference(id, &reference).inspect_err(|_| {
                self.delete_component(id);
            })?;
        }
        let c = self.components.iter_mut().find(|c| c.id == id).unwrap();
        c.part = Some(part);
        c.pads = pads;
        // The pads may carry what a newer version holds (paste openings,
        // embedded files).
        self.refresh_version();
        Ok(id)
    }
    /// Give a placed part the label a host keeps for it, such as its reference
    /// designator. Labels are nonempty and unique in the document.
    pub fn set_reference(&mut self, id: Uuid, reference: &str) -> Result<(), String> {
        let reference = reference.trim();
        if reference.is_empty() {
            return Err("A label cannot be empty".into());
        }
        if self
            .components
            .iter()
            .any(|c| c.id != id && c.reference == reference)
        {
            return Err(format!("{reference} is already used by another part"));
        }
        let c = self
            .components
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or("Component no longer exists")?;
        c.reference = reference.into();
        Ok(())
    }
    /// Give each of `ids` the value `value` (`10k`), as one edit: the value the
    /// sheet draws under the reference, and the one the BOM groups by and the
    /// netlist and pick-and-place write. Taken as given, as the Inspector's field
    /// types it (trimming there would eat the space of `10 k` as it is typed); an
    /// empty value is allowed, as KiCad allows it. Returns how many changed.
    pub fn set_value(&mut self, ids: &[Uuid], value: &str) -> usize {
        let mut changed = 0;
        for c in self.components.iter_mut().filter(|c| ids.contains(&c.id)) {
            if c.value != value {
                c.value = value.into();
                changed += 1;
            }
        }
        changed
    }
    /// The components that still carry the value their symbol gave them when
    /// they were placed ([`Symbol::default_value`]) and are placed from the same
    /// symbol as `id`, other than `id` itself, in reference order: the parts a
    /// value typed for `id` is offered to as well.
    pub fn unvalued_siblings(&self, id: Uuid) -> Vec<Uuid> {
        let Some(c) = self.components.iter().find(|c| c.id == id) else {
            return vec![];
        };
        let mut siblings: Vec<&Component> = self
            .components
            .iter()
            .filter(|o| {
                o.id != id
                    && o.is_valued_part()
                    && o.symbol.library_id == c.symbol.library_id
                    && o.value == o.symbol.default_value()
            })
            .collect();
        siblings.sort_by(|a, b| footprint::natural_cmp(&a.reference, &b.reference));
        siblings.into_iter().map(|o| o.id).collect()
    }
    /// Every part the document has components from, with the version each was copied
    /// from. A host compares these against its own parts to find what to refresh.
    pub fn parts(&self) -> Vec<PartSource> {
        let mut parts: Vec<_> = self
            .components
            .iter()
            .filter_map(|c| c.part.clone())
            .collect();
        parts.sort();
        parts.dedup();
        parts
    }
    /// Take a new version of one part into every component placed from it: its symbol
    /// and pads are copied again, and each component records `signature`. `renames`
    /// maps a pin label of the old version to its label in the new one; connections on
    /// a renamed pin move to its new label, connections on the pins whose labels remain
    /// stay, and the rest go. Returns how many components were refreshed. A refusal
    /// leaves the document as it was.
    pub fn refresh_part(
        &mut self,
        key: &str,
        symbol: &Symbol,
        pads: Option<&board::Footprint>,
        signature: &str,
        renames: &BTreeMap<String, String>,
    ) -> Result<usize, String> {
        if signature.trim().is_empty() {
            return Err("A part needs a key and a signature".into());
        }
        let stale: Vec<Uuid> = self
            .components
            .iter()
            .filter(|c| {
                c.part
                    .as_ref()
                    .is_some_and(|p| p.key == key && p.signature != signature)
            })
            .map(|c| c.id)
            .collect();
        let mut draft = self.clone();
        for id in &stale {
            draft.rebind(*id, symbol, pads, renames, |part| part.signature = signature.into())?;
        }
        *self = draft;
        Ok(stale.len())
    }
    /// Take a new version of a part into ONE placed component — the
    /// per-component half of [`Document::refresh_part`], for a host that
    /// decides component by component which version each carries.
    ///
    /// A host whose parts nest cannot name one key and mean them all: the same
    /// key spells a different part at every level of an assembly tree, and one
    /// occurrence's version lives in its OWN parent's library. Such a host
    /// resolves each component's device itself and hands the result here.
    /// `renames` and the atomicity are [`Document::refresh_part`]'s; only the
    /// [`PartSource`]'s `signature` is re-stamped, so a component keeps the key
    /// it was placed from — [`Document::relink`] is the call that moves that.
    pub fn refresh_component(
        &mut self,
        component: Uuid,
        symbol: &Symbol,
        pads: Option<&board::Footprint>,
        signature: &str,
        renames: &BTreeMap<String, String>,
    ) -> Result<(), String> {
        if signature.trim().is_empty() {
            return Err("A part needs a key and a signature".into());
        }
        let mut draft = self.clone();
        draft.rebind(component, symbol, pads, renames, |part| part.signature = signature.into())?;
        *self = draft;
        Ok(())
    }
    /// Copy one part version into ONE placed component: its terminals move by
    /// `renames`, its symbol and pads are replaced, its board placement follows
    /// the new footprint (and goes when the part has none), and `bind` says what
    /// becomes of its [`PartSource`]. The ONE place a component takes a new
    /// version of a part, whether that is the same part refreshed
    /// ([`Document::refresh_part`], [`Document::refresh_component`]) or a
    /// different device ([`Document::relink`]).
    fn rebind(
        &mut self,
        id: Uuid,
        symbol: &Symbol,
        pads: Option<&board::Footprint>,
        renames: &BTreeMap<String, String>,
        bind: impl FnOnce(&mut PartSource),
    ) -> Result<(), String> {
        self.rename_terminals(id, renames);
        self.replace_component_symbol(id, symbol.clone())?;
        let c = self
            .components
            .iter_mut()
            .find(|c| c.id == id)
            .ok_or("Component no longer exists")?;
        c.pads = pads.cloned();
        if let Some(part) = &mut c.part {
            bind(part);
        }
        if let Some(pads) = pads
            && let Some(placement) = self.board.placements.iter_mut().find(|p| p.component == id)
        {
            placement.footprint = pads.clone();
        }
        if pads.is_none() {
            self.board.placements.retain(|placement| placement.component != id);
        }
        self.refresh_version();
        Ok(())
    }
    /// Bind a placed component to a DIFFERENT device — the resolving half of
    /// the UNLINKED lane.
    ///
    /// A sheet component names its device by OCCURRENCE ([`PartSource::instance`]),
    /// and neither half of that is stable on its own: an occurrence chain
    /// changes whenever the device is moved in the assembly tree, and the
    /// parts-library key is not stable across a part's version history. When
    /// the binding cannot be resolved the component goes UNLINKED and the USER
    /// picks its device; this is what that pick does. Nothing is guessed at
    /// here, and nothing but the binding moves: the component keeps where it
    /// sits, what it is called, and every wire landing on a pin it still has.
    ///
    /// A device already placed on this sheet is refused, as
    /// [`Document::place_assembly_component`] refuses one.
    pub fn relink(
        &mut self,
        component: Uuid,
        part: PartSource,
        symbol: &Symbol,
        pads: Option<&board::Footprint>,
        renames: &BTreeMap<String, String>,
    ) -> Result<(), String> {
        if part.signature.trim().is_empty() {
            return Err("A part needs a key and a signature".into());
        }
        if !self.components.iter().any(|c| c.id == component) {
            return Err("Component no longer exists".into());
        }
        if let Some(instance) = &part.instance
            && self.components.iter().any(|c| {
                c.id != component
                    && c.part.as_ref().and_then(|p| p.instance.as_ref()) == Some(instance)
            })
        {
            return Err("This native assembly instance is already placed".into());
        }
        let mut draft = self.clone();
        // A component drawn without a part has none to bind; give it one, so a
        // legacy symbol can be linked to a device for the first time.
        if let Some(c) = draft.components.iter_mut().find(|c| c.id == component)
            && c.part.is_none()
        {
            c.part = Some(part.clone());
        }
        draft.rebind(component, symbol, pads, renames, |bound| *bound = part)?;
        *self = draft;
        Ok(())
    }
    /// Move every terminal of component `id` from an old pin label to its new one.
    /// All move at once, so two labels that trade places swap rather than merge.
    fn rename_terminals(&mut self, id: Uuid, renames: &BTreeMap<String, String>) {
        let rename = |terminal: &mut Terminal| {
            if terminal.component == id
                && let Some(label) = renames.get(&terminal.pin)
            {
                terminal.pin = label.clone();
            }
        };
        let terminals = self
            .wires
            .iter_mut()
            .flat_map(|w| [w.start.as_mut(), w.end.as_mut()])
            .chain(self.labels.iter_mut().map(|l| l.terminal.as_mut()));
        for terminal in terminals.flatten() {
            rename(terminal);
        }
        // The check's markers follow their pin the same way.
        for terminal in self.no_connects.iter_mut().chain(self.power_flags.iter_mut()) {
            rename(terminal);
        }
        // And so does the function chosen for a pin.
        if let Some(c) = self.components.iter_mut().find(|c| c.id == id) {
            let functions = std::mem::take(&mut c.pin_functions);
            c.pin_functions = functions
                .into_iter()
                .map(|(pin, function)| (renames.get(&pin).cloned().unwrap_or(pin), function))
                .collect();
        }
    }
    pub fn add_wire(&mut self, a: Point, b: Point) {
        if self.kind != DocumentKind::Wiring
            && a != b
            && (a.x == b.x || a.y == b.y)
            && !self
                .wires
                .iter()
                .any(|w| (w.a == a && w.b == b) || (w.a == b && w.b == a))
        {
            let mut wire = Wire::new(a, b);
            wire.start = self.net_terminal_at(a);
            wire.end = self.net_terminal_at(b);
            self.wires.push(wire);
        }
    }
    /// Create or rename the flag attached to this pin. Equal names share a net.
    pub fn set_net_flag(&mut self, terminal: Terminal, name: &str) -> Result<Uuid, String> {
        if self.kind == DocumentKind::Wiring {
            return Err("A wiring diagram has no nets".into());
        }
        self.net_reaches(&terminal)?;
        let name = name.trim();
        if name.is_empty() {
            return Err("Enter a net name".into());
        }
        let at = self
            .terminal_position(&terminal)
            .ok_or("Terminal no longer exists")?;
        if let Some(label) = self
            .labels
            .iter_mut()
            .find(|l| l.terminal.as_ref() == Some(&terminal))
        {
            label.name = name.into();
            label.at = at;
            return Ok(label.id);
        }
        let id = Uuid::new_v4();
        self.labels.push(Label {
            flag: true,
            rotation: 0,
            id,
            name: name.into(),
            at,
            terminal: Some(terminal),
        });
        Ok(id)
    }
    /// Move the tip; free wire endpoints follow, and direct pin contact is
    /// recomputed at the new location.
    pub fn transform_label(&mut self, id: Uuid, at: Point, rotation: u8) {
        let terminal = self.net_terminal_at(at);
        let Some(label) = self.labels.iter_mut().find(|l| l.id == id) else {
            return;
        };
        let old = label.at;
        label.flag |= label.terminal.is_some();
        label.at = at;
        label.rotation = rotation % 4;
        label.terminal = terminal;
        for wire in &mut self.wires {
            let a = if wire.a == old && wire.start.is_none() {
                at
            } else {
                wire.a
            };
            let b = if wire.b == old && wire.end.is_none() {
                at
            } else {
                wire.b
            };
            wire.follow(a, b);
        }
    }
    pub fn terminal_position(&self, terminal: &Terminal) -> Option<Point> {
        let c = self
            .components
            .iter()
            .find(|c| c.id == terminal.component)?;
        c.symbol
            .pins
            .iter()
            .find(|p| p.number == terminal.pin)
            .map(|p| c.pin_at(p))
    }
    /// [`Document::terminal_at`], for a net: never a pin of a sheet's part off the board.
    pub fn net_terminal_at(&self, at: Point) -> Option<Terminal> {
        self.terminal_at(at).filter(|t| self.net_reaches(t).is_ok())
    }
    pub fn terminal_at(&self, at: Point) -> Option<Terminal> {
        self.components.iter().find_map(|c| {
            c.symbol
                .pins
                .iter()
                .find(|p| c.pin_at(p) == at)
                .map(|p| Terminal {
                    component: c.id,
                    pin: p.number.clone(),
                })
        })
    }
    /// Short orthogonal route with outward terminal leads. Avoid crossing other
    /// terminal positions; this is deliberately not a full obstacle router.
    pub fn connection_path(&self, start: &Terminal, end: &Terminal) -> Option<Vec<Point>> {
        let a = self.terminal_position(start)?;
        let b = self.terminal_position(end)?;
        let outward = |t: &Terminal, at: Point| -> Option<Point> {
            let c = self.components.iter().find(|c| c.id == t.component)?;
            let p = c.symbol.pins.iter().find(|p| p.number == t.pin)?;
            let inside = c.pin_end(p);
            Some(Point::new(
                (at.x - inside.x).signum() * 2540,
                (at.y - inside.y).signum() * 2540,
            ))
        };
        let da = outward(start, a)?;
        let db = outward(end, b)?;
        let sa = a.offset(da);
        let sb = b.offset(db);
        let pins: Vec<_> = self
            .components
            .iter()
            .flat_map(|c| c.symbol.pins.iter().map(|p| c.pin_at(p)))
            .collect();
        let min_x = pins
            .iter()
            .map(|p| p.x)
            .min()
            .unwrap_or(0)
            .min(sa.x)
            .min(sb.x)
            - 5080;
        let max_x = pins
            .iter()
            .map(|p| p.x)
            .max()
            .unwrap_or(0)
            .max(sa.x)
            .max(sb.x)
            + 5080;
        let min_y = pins
            .iter()
            .map(|p| p.y)
            .min()
            .unwrap_or(0)
            .min(sa.y)
            .min(sb.y)
            - 5080;
        let max_y = pins
            .iter()
            .map(|p| p.y)
            .max()
            .unwrap_or(0)
            .max(sa.y)
            .max(sb.y)
            + 5080;
        let mut candidates = vec![
            vec![a, sa, Point::new(sb.x, sa.y), sb, b],
            vec![a, sa, Point::new(sa.x, sb.y), sb, b],
        ];
        for x in [min_x, max_x] {
            candidates.push(vec![a, sa, Point::new(x, sa.y), Point::new(x, sb.y), sb, b]);
        }
        for y in [min_y, max_y] {
            candidates.push(vec![a, sa, Point::new(sa.x, y), Point::new(sb.x, y), sb, b]);
        }
        candidates
            .into_iter()
            .filter_map(|p| {
                let mut w = Wire::new(a, b);
                w.set_points(p);
                let p = w.points();
                let first = Point::new(p[1].x - a.x, p[1].y - a.y);
                let n = p.len();
                let last = Point::new(p[n - 2].x - b.x, p[n - 2].y - b.y);
                let dot = |x: Point, y: Point| {
                    i64::from(x.x) * i64::from(y.x) + i64::from(x.y) * i64::from(y.y)
                };
                if dot(first, da) <= 0 || dot(last, db) <= 0 {
                    return None;
                }
                if pins
                    .iter()
                    .filter(|p| **p != a && **p != b)
                    .any(|pin| p.windows(2).any(|s| on_segment(*pin, s[0], s[1])))
                {
                    return None;
                }
                let length: u64 = p
                    .windows(2)
                    .map(|s| {
                        u64::from(s[0].x.abs_diff(s[1].x)) + u64::from(s[0].y.abs_diff(s[1].y))
                    })
                    .sum();
                Some((length, p))
            })
            .min_by_key(|(length, _)| *length)
            .map(|(_, p)| p)
    }
    pub fn target_position(&self, target: &ConnectionTarget) -> Option<Point> {
        match target {
            ConnectionTarget::Terminal(t) => self.terminal_position(t),
            ConnectionTarget::Junction(p) => {
                (self.junctions.contains(p) || self.labels.iter().any(|l| l.at == *p)).then_some(*p)
            }
        }
    }
    pub fn target_path(
        &self,
        start: &ConnectionTarget,
        end: &ConnectionTarget,
    ) -> Option<Vec<Point>> {
        let a = self.target_position(start)?;
        let b = self.target_position(end)?;
        if let (ConnectionTarget::Terminal(start), ConnectionTarget::Terminal(end)) = (start, end) {
            return Some(
                self.connection_path(start, end)
                    .unwrap_or_else(|| vec![a, Point::new(b.x, a.y), b]),
            );
        }
        Some(vec![a, Point::new(b.x, a.y), b])
    }
    pub fn connect_targets(
        &mut self,
        start: ConnectionTarget,
        end: ConnectionTarget,
    ) -> Option<Uuid> {
        self.connect_targets_as(start, end, self.kind == DocumentKind::Wiring)
    }
    /// [`Document::connect_targets`] drawing a harness wire (`harness`) or a net.
    /// Only a [`DocumentKind::Sheet`] holds both; the other kinds draw their own.
    pub fn connect_targets_as(
        &mut self,
        start: ConnectionTarget,
        end: ConnectionTarget,
        harness: bool,
    ) -> Option<Uuid> {
        if let (ConnectionTarget::Terminal(a), ConnectionTarget::Terminal(b)) = (&start, &end) {
            return self.connect_as(a.clone(), b.clone(), harness);
        }
        if self.kind == DocumentKind::Wiring || (harness && self.kind == DocumentKind::Sheet) {
            return None; // Connections run pin to pin; there are no junctions.
        }
        for target in [&start, &end] {
            if let ConnectionTarget::Terminal(t) = target
                && self.net_reaches(t).is_err()
            {
                return None;
            }
        }
        let a = self.target_position(&start)?;
        let b = self.target_position(&end)?;
        if a == b
            || self
                .wires
                .iter()
                .any(|w| (w.a == a && w.b == b) || (w.a == b && w.b == a))
        {
            return None;
        }
        let mut w = Wire::new(a, b);
        w.set_points(self.target_path(&start, &end)?);
        if let ConnectionTarget::Terminal(t) = start {
            w.start = Some(t);
        }
        if let ConnectionTarget::Terminal(t) = end {
            w.end = Some(t);
        }
        let id = w.id;
        self.wires.push(w);
        Some(id)
    }
    pub fn connect(&mut self, start: Terminal, end: Terminal) -> Option<Uuid> {
        self.connect_as(start, end, self.kind == DocumentKind::Wiring)
    }
    /// [`Document::connect`] drawing a harness wire (`harness`) or a net. A schematic
    /// draws only nets and a wiring diagram only harness wires, whatever is asked.
    pub fn connect_as(&mut self, start: Terminal, end: Terminal, harness: bool) -> Option<Uuid> {
        let harness = match self.kind {
            DocumentKind::Schematic => false,
            DocumentKind::Wiring => true,
            DocumentKind::Sheet => harness,
        };
        if start == end {
            return None;
        }
        if !harness && (self.net_reaches(&start).is_err() || self.net_reaches(&end).is_err()) {
            return None;
        }
        if harness && (self.harness_reaches(&start).is_err() || self.harness_reaches(&end).is_err()) {
            return None;
        }
        let a = self.terminal_position(&start)?;
        let b = self.terminal_position(&end)?;
        if a == b {
            return None;
        }
        if self.wires.iter().any(|w| {
            self.is_harness(w) == harness
                && ((w.start.as_ref() == Some(&start) && w.end.as_ref() == Some(&end))
                    || (w.start.as_ref() == Some(&end) && w.end.as_ref() == Some(&start)))
        }) {
            return None;
        }
        let wiring = harness;
        if wiring && (self.attached_harness_wire(&start).is_some() || self.attached_harness_wire(&end).is_some()) {
            return None;
        }
        let mut wire = Wire::new(a, b);
        wire.set_points(
            self.connection_path(&start, &end)
                .unwrap_or_else(|| vec![a, Point::new(b.x, a.y), b]),
        );
        wire.start = Some(start);
        wire.end = Some(end);
        if wiring {
            let mut n = 1;
            while self
                .wires
                .iter()
                .any(|w| w.connection_id == format!("W{n}"))
            {
                n += 1;
            }
            wire.connection_id = format!("W{n}");
            wire.harness = self.kind == DocumentKind::Sheet;
        }
        let id = wire.id;
        self.wires.push(wire);
        Some(id)
    }
    /// The HARNESS wire with an end attached to this pin, if any: the connection a
    /// harness pin takes one of. A net on the same pin is not one.
    pub fn attached_harness_wire(&self, terminal: &Terminal) -> Option<&Wire> {
        self.wires.iter().find(|w| {
            self.is_harness(w)
                && (w.start.as_ref() == Some(terminal) || w.end.as_ref() == Some(terminal))
        })
    }
    /// The wire with an end attached to this pin, if any.
    pub fn attached_wire(&self, terminal: &Terminal) -> Option<&Wire> {
        self.wires
            .iter()
            .find(|w| w.start.as_ref() == Some(terminal) || w.end.as_ref() == Some(terminal))
    }
    /// A pin as reference and pin number, such as `R1.2`.
    pub fn terminal_name(&self, terminal: &Terminal) -> String {
        let reference = self
            .components
            .iter()
            .find(|c| c.id == terminal.component)
            .map_or("?", |c| c.reference.as_str());
        format!("{reference}.{}", terminal.pin)
    }
    /// A wiring diagram's point-to-point connections, ordered by connection ID. Each runs
    /// from the pin its wire was drawn from; a port is a pin number.
    pub fn connections(&self) -> Vec<Connection> {
        let reference = |t: &Terminal| {
            self.components
                .iter()
                .find(|c| c.id == t.component)
                .map(|c| c.reference.clone())
        };
        let mut rows: Vec<_> = self
            .wires
            .iter()
            .filter(|w| self.is_harness(w))
            .filter_map(|w| {
                let (start, end) = (w.start.as_ref()?, w.end.as_ref()?);
                Some(Connection {
                    connection_id: w.connection_id.clone(),
                    from_ref_des: reference(start)?,
                    from_port: start.pin.clone(),
                    to_ref_des: reference(end)?,
                    to_port: end.pin.clone(),
                    stock_part_number: w.stock_part_number.clone(),
                })
            })
            .collect();
        rows.sort_by(|a, b| id_order(&a.connection_id).cmp(&id_order(&b.connection_id)));
        rows
    }
    /// The connection list as CSV: a header row, then one row per connection.
    pub fn connections_csv(&self) -> Result<String, String> {
        if self.kind == DocumentKind::Schematic {
            return Err("Only a wiring diagram has a connection list".into());
        }
        self.validate()?;
        let mut csv =
            String::from("connectionID,fromRefDes,fromPort,toRefDes,toPort,stockPartNumber\n");
        for c in self.connections() {
            let fields = [
                &c.connection_id,
                &c.from_ref_des,
                &c.from_port,
                &c.to_ref_des,
                &c.to_port,
                &c.stock_part_number,
            ];
            csv.push_str(&fields.map(|f| csv_field(f)).join(","));
            csv.push('\n');
        }
        Ok(csv)
    }
    /// Bring every component whose symbol the KiCad import wrote before gates
    /// existed up to the gate shape ([`Symbol::migrate_legacy_units`]), each
    /// gate placed exactly where the symbol drawn whole put it, so no pin, wire
    /// or flag moves. Returns the references of the components it changed.
    ///
    /// A host calls this where it OPENS a stored sheet, and adopts the result
    /// as part of the document rather than as an edit: nothing the user drew
    /// changes, and a sheet not saved again is migrated the same way the next
    /// time it is opened.
    pub fn migrate_legacy_units(&mut self) -> Vec<String> {
        let mut migrated = vec![];
        for c in &mut self.components {
            if c.symbol.migrate_legacy_units() {
                c.gates.clear();
                c.sync_gates();
                migrated.push(c.reference.clone());
            }
        }
        migrated
    }
    /// Replace one instance's definition, retaining connectivity by pin number.
    pub fn replace_component_symbol(&mut self, id: Uuid, mut symbol: Symbol) -> Result<(), String> {
        symbol.migrate_legacy_units();
        let mut draft = self.clone();
        let c = draft
            .components
            .iter()
            .find(|c| c.id == id)
            .ok_or("Component no longer exists")?;
        let (at, rotation) = (c.at, c.rotation);
        draft.transform_component(id, at, rotation); // bind legacy endpoints before changing geometry
        let valid_terminal =
            |t: &Terminal| t.component != id || symbol.pins.iter().any(|p| p.number == t.pin);
        {
            // A connection needs both of its pins; one that loses a pin goes with it.
            let kind = draft.kind;
            draft.wires.retain(|w| {
                !Self::harness_in(kind, w)
                    || (w.start.as_ref().is_none_or(valid_terminal)
                        && w.end.as_ref().is_none_or(valid_terminal))
            });
        }
        for wire in &mut draft.wires {
            if wire.start.as_ref().is_some_and(|t| !valid_terminal(t)) {
                wire.start = None;
            }
            if wire.end.as_ref().is_some_and(|t| !valid_terminal(t)) {
                wire.end = None;
            }
        }
        for label in &mut draft.labels {
            if label.terminal.as_ref().is_some_and(|t| !valid_terminal(t)) {
                label.flag = true;
                label.terminal = None;
            }
        }
        draft.no_connects.retain(valid_terminal);
        draft.power_flags.retain(valid_terminal);
        let c = draft.components.iter_mut().find(|c| c.id == id).unwrap();
        // A chosen function the new version still offers on that pin stays;
        // the rest go, and those pins read their main names again.
        c.pin_functions.retain(|number, function| {
            symbol.pins.iter().any(|p| &p.number == number && p.alternates.contains(function))
        });
        c.symbol = symbol;
        c.sync_gates();
        draft.transform_component(id, at, rotation);
        draft.validate()?;
        *self = draft;
        Ok(())
    }
    /// Infer attachments on legacy/free wires before moving, then keep them attached.
    /// A component whose gates are placed apart moves as one: every gate goes
    /// with it, turned about `at` by the same quarter turns.
    pub fn transform_component(&mut self, id: Uuid, at: Point, rotation: u8) {
        self.reposition(id, |c| {
            let turn = (rotation % 4 + 4 - c.rotation) % 4;
            for g in &mut c.gates {
                g.at = Point::new(g.at.x - c.at.x, g.at.y - c.at.y).rotate(turn).offset(at);
                g.rotation = (g.rotation + turn) % 4;
            }
            let rotated = c.rotation != rotation % 4;
            c.at = at;
            c.rotation = rotation % 4;
            rotated
        });
    }
    /// Mirror a component left to right on the sheet, about where it sits: its
    /// gates mirror with it, each about the component's place, and its wires
    /// and flags follow as they follow a turn. Mirroring twice gives it back.
    pub fn mirror_component(&mut self, id: Uuid) {
        self.reposition(id, |c| {
            for g in &mut c.gates {
                g.at = Point::new(2 * c.at.x - g.at.x, g.at.y);
                g.rotation = (4 - g.rotation % 4) % 4;
            }
            c.mirror = !c.mirror;
            c.rotation = (4 - c.rotation % 4) % 4;
            true
        });
        self.version = self.expected_version();
    }
    /// Set whether a part is in the bill of materials, fitted and in the
    /// position file ([`Fitting`]); the document takes the fitting's version
    /// while any part is not fitted as usual. Power symbols are no parts and
    /// are left as they are. Returns whether anything changed.
    pub fn set_fitting(&mut self, id: Uuid, fitting: Fitting) -> bool {
        let Some(c) = self
            .components
            .iter_mut()
            .find(|c| c.id == id && c.symbol.power_net.is_none())
        else {
            return false;
        };
        if c.fitting == fitting {
            return false;
        }
        c.fitting = fitting;
        self.version = self.expected_version();
        true
    }
    /// Move and turn ONE gate of a component whose gates are placed apart
    /// ([`Component::gates`]); its wires and flags follow as they follow a
    /// component. Nothing happens for a gate the component does not place.
    pub fn transform_gate(&mut self, id: Uuid, gate: u32, at: Point, rotation: u8) {
        self.reposition(id, |c| {
            let Some(g) = c.gates.iter_mut().find(|g| g.gate == gate) else {
                return false;
            };
            let rotated = g.rotation != rotation % 4;
            g.at = at;
            g.rotation = rotation % 4;
            rotated
        });
    }
    /// Change where component `id` is drawn with `change`, which says whether it
    /// turned anything; wires attached to it follow (a turn reroutes them) and
    /// its flags move with their pins.
    fn reposition(&mut self, id: Uuid, change: impl FnOnce(&mut Component) -> bool) {
        let bindings: Vec<_> = self
            .wires
            .iter()
            .map(|w| {
                // On a sheet a net's loose end never binds to a part off the board.
                let at = |p: Point| {
                    self.terminal_at(p).filter(|t| self.is_harness(w) || self.net_reaches(t).is_ok())
                };
                (w.start.clone().or_else(|| at(w.a)), w.end.clone().or_else(|| at(w.b)))
            })
            .collect();
        // Which way each flag's pin on this component points, before the turn.
        let leads_before: Vec<_> = self
            .labels
            .iter()
            .map(|l| l.terminal.as_ref().filter(|t| t.component == id).and_then(|t| self.lead(t)))
            .collect();
        let Some(c) = self.components.iter_mut().find(|c| c.id == id) else {
            return;
        };
        let rotated = change(c);
        let routes: Vec<_> = bindings
            .iter()
            .map(|(a, b)| {
                if rotated && a.as_ref().is_some_and(|t| t.component == id)
                    || rotated && b.as_ref().is_some_and(|t| t.component == id)
                {
                    a.as_ref()
                        .zip(b.as_ref())
                        .and_then(|(a, b)| self.connection_path(a, b))
                } else {
                    None
                }
            })
            .collect();
        let positions: Vec<_> = bindings
            .iter()
            .map(|(a, b)| {
                (
                    a.as_ref().and_then(|t| self.terminal_position(t)),
                    b.as_ref().and_then(|t| self.terminal_position(t)),
                )
            })
            .collect();
        for (((w, (start, end)), (a, b)), route) in self
            .wires
            .iter_mut()
            .zip(bindings)
            .zip(positions)
            .zip(routes)
        {
            w.start = start;
            w.end = end;
            w.follow(a.unwrap_or(w.a), b.unwrap_or(w.b));
            if let Some(route) = route {
                w.set_points(route);
            }
        }
        let flag_positions: Vec<_> = self
            .labels
            .iter()
            .map(|l| l.terminal.as_ref().and_then(|t| self.terminal_position(t)))
            .collect();
        let leads_after: Vec<_> = self
            .labels
            .iter()
            .map(|l| l.terminal.as_ref().filter(|t| t.component == id).and_then(|t| self.lead(t)))
            .collect();
        for (((label, at), before), after) in self
            .labels
            .iter_mut()
            .zip(flag_positions)
            .zip(leads_before)
            .zip(leads_after)
        {
            if let Some(at) = at {
                label.at = at;
            }
            // A flag turns with the pin it stands on, by the same quarter
            // turns, so one set to point away from a gate still does after the
            // gate turns. Relative, so a flag the user turned keeps that.
            if let (Some(before), Some(after)) = (before, after)
                && let Some(turn) = (0..4u8).find(|&k| before.rotate(k) == after)
            {
                label.rotation = (label.rotation + turn) % 4;
            }
        }
    }
    /// The way a pin's lead runs on the sheet, from its terminal toward its
    /// body, as a unit step along one axis; `None` for a pin of no length or
    /// a terminal that no longer exists.
    fn lead(&self, terminal: &Terminal) -> Option<Point> {
        let c = self.components.iter().find(|c| c.id == terminal.component)?;
        let pin = c.symbol.pins.iter().find(|p| p.number == terminal.pin)?;
        let (at, end) = (c.pin_at(pin), c.pin_end(pin));
        let step = Point::new((end.x - at.x).signum(), (end.y - at.y).signum());
        (step != Point::default()).then_some(step)
    }
    /// Where a new component drawn with `symbol` can go without covering one already
    /// on the sheet: the first free cell, row by row and eight to a row, of a grid
    /// that starts at the sheet origin. A cell is the symbol's own box plus a gap:
    /// 10.16 mm across, which is room for the reference and value an editor writes
    /// to the right of a symbol (two lines of text, some 80 points wide at the
    /// default zoom), and 5.08 mm down. The origin itself when it is free, so the
    /// first part lands where it always did.
    ///
    /// A host that seats parts on its own, with no pointer to say where, asks this
    /// rather than stacking every part at the origin: stacked parts publish the same
    /// rect, and a click or a drag reaches only the one drawn last (the eCAD workflow
    /// audit, issue 6).
    pub fn open_spot(&self, symbol: &Symbol) -> Point {
        const ACROSS: i32 = 10160;
        const DOWN: i32 = 5080;
        let (lo, hi) = symbol_extent(symbol, 0);
        let cell = |span: i32, gap: i32| (span.max(0) + gap + 1269) / 1270 * 1270;
        let (w, h) = (cell(hi.x - lo.x, ACROSS), cell(hi.y - lo.y, DOWN));
        let taken: Vec<(Point, Point)> = self
            .components
            .iter()
            .flat_map(Component::sheet_boxes)
            .map(|(_, a, b)| (a, b))
            .collect();
        let (x, y) = (ACROSS / 2, DOWN / 2);
        for row in 0..256 {
            for col in 0..8 {
                let at = Point::new(col * w, row * h);
                let (a, b) = (lo.offset(at), hi.offset(at));
                let clear = taken.iter().all(|(c, d)| {
                    a.x - x > d.x || b.x + x < c.x || a.y - y > d.y || b.y + y < c.y
                });
                if clear {
                    return at;
                }
            }
        }
        Point::default()
    }
    /// Whether component `id` covers part of another component, each taken as the box
    /// its symbol spans grown by half a sheet grid step (635 µm) on every side — so a
    /// symbol that is only a row of pins, whose box has no height, still covers one
    /// drawn on top of it, and parts a whole grid step apart do not.
    pub fn covers_another(&self, id: Uuid) -> bool {
        let spans = |c: &Component| -> Vec<(Point, Point)> {
            c.sheet_boxes()
                .into_iter()
                .map(|(_, a, b)| (a.offset(Point::new(-635, -635)), b.offset(Point::new(635, 635))))
                .collect()
        };
        let Some(mine) = self.components.iter().find(|c| c.id == id).map(spans) else {
            return false;
        };
        self.components
            .iter()
            .filter(|c| c.id != id)
            .flat_map(spans)
            .any(|(c, d)| mine.iter().any(|(a, b)| a.x < d.x && c.x < b.x && a.y < d.y && c.y < b.y))
    }
    pub fn delete_component(&mut self, id: Uuid) {
        self.components.retain(|c| c.id != id);
        self.board.placements.retain(|p| p.component != id);
        self.labels
            .retain(|l| !l.terminal.as_ref().is_some_and(|t| t.component == id));
        self.no_connects.retain(|t| t.component != id);
        self.power_flags.retain(|t| t.component != id);
        {
            // A connection needs both of its pins.
            let kind = self.kind;
            let attached = |t: &Option<Terminal>| t.as_ref().is_some_and(|t| t.component == id);
            self.wires
                .retain(|w| !Self::harness_in(kind, w) || (!attached(&w.start) && !attached(&w.end)));
        }
        for w in &mut self.wires {
            if w.start.as_ref().is_some_and(|t| t.component == id) {
                w.start = None;
            }
            if w.end.as_ref().is_some_and(|t| t.component == id) {
                w.end = None;
            }
        }
    }
    pub fn from_json(text: &str) -> Result<Self, String> {
        Self::migrated(serde_json::from_str(text).map_err(|e| e.to_string())?)
    }
    pub fn to_json(&self) -> Result<String, String> {
        if self.feature_gone() {
            return self.at_expected_version().to_json();
        }
        self.validate()?;
        serde_json::to_string_pretty(self).map_err(|e| e.to_string())
    }
    /// A copy at the version its content needs: one whose last mirrored part
    /// or note went is written at the version it had before, as if it never
    /// had one.
    fn at_expected_version(&self) -> Self {
        let mut copy = self.clone();
        copy.version = copy.expected_version();
        copy
    }
    /// At the mirror's, the notes' or the fitting's version with what needed
    /// it gone: the last mirrored part was deleted or mirrored back, the last
    /// note deleted, or the last part fitted as usual again.
    fn feature_gone(&self) -> bool {
        [
            MIRROR_DOCUMENT_VERSION,
            note::NOTES_DOCUMENT_VERSION,
            FITTING_DOCUMENT_VERSION,
            BOARD_CONSTRAINTS_DOCUMENT_VERSION,
            EMBEDDED_FILES_DOCUMENT_VERSION,
            GATE_MIRROR_DOCUMENT_VERSION,
            board::stackup::SETTINGS_DOCUMENT_VERSION,
            note::IMAGES_DOCUMENT_VERSION,
            board::zones::ZONE_SETTINGS_DOCUMENT_VERSION,
            board::DECLARED_NETS_DOCUMENT_VERSION,
            board::KEPT_RULES_DOCUMENT_VERSION,
            GENERATED_SHEET_DOCUMENT_VERSION,
            board::PASTE_APERTURES_DOCUMENT_VERSION,
            board::PAD_ZONE_CONNECTION_DOCUMENT_VERSION,
            board::RULE_CONDITIONS_DOCUMENT_VERSION,
            board::CLEARANCE_RULES_DOCUMENT_VERSION,
            board::field_text::REFERENCE_TEXT_DOCUMENT_VERSION,
            board::field_text::VALUE_TEXT_DOCUMENT_VERSION,
            board::SILK_CLEARANCE_DOCUMENT_VERSION,
            board::footprint_texts::FOOTPRINT_TEXTS_DOCUMENT_VERSION,
            board::field_text::VERTICAL_JUSTIFY_DOCUMENT_VERSION,
            graphic::PASTE_DRAWINGS_DOCUMENT_VERSION,
            graphic::MASK_DRAWINGS_DOCUMENT_VERSION,
            graphic::COPPER_DRAWINGS_DOCUMENT_VERSION,
            part_fields::PART_FIELDS_DOCUMENT_VERSION,
            board::net_ties::NET_TIES_DOCUMENT_VERSION,
            board::kept::KEPT_DOCUMENT_VERSION,
        ]
        .contains(&self.version)
            && self.version > self.expected_version()
    }
    /// Whether a footprint here keeps files inside the board file, on the
    /// board, in a part's own pads or in the board's store.
    pub fn has_embedded_files(&self) -> bool {
        !self.board.embedded_files.is_empty()
            || self.board.placements.iter().any(|p| !p.footprint.embedded.is_empty())
            || self.components.iter().any(|c| c.pads.as_ref().is_some_and(|f| !f.embedded.is_empty()))
    }
    /// Whether a footprint here, on the board or in a part's own pads, has a
    /// paste opening with no copper ([`board::PasteAperture`]).
    pub fn has_paste_apertures(&self) -> bool {
        self.board.placements.iter().any(|p| !p.footprint.apertures.is_empty())
            || self.components.iter().any(|c| c.pads.as_ref().is_some_and(|f| !f.apertures.is_empty()))
    }
    /// Whether something here, on the board, in a footprint or in a part's own
    /// pads, is drawn on one of `layers`.
    pub fn has_drawings_on(&self, layers: [graphic::GraphicLayer; 2]) -> bool {
        let own = |f: &board::Footprint| f.graphics.iter().any(|g| layers.contains(&g.layer));
        self.board.graphics.iter().any(|g| layers.contains(&g.graphic.layer))
            || self.board.placements.iter().any(|p| own(&p.footprint))
            || self.components.iter().any(|c| c.pads.as_ref().is_some_and(own))
    }
    /// Whether a footprint here, on the board or in a part's own pads, has net
    /// tie groups.
    pub fn has_net_ties(&self) -> bool {
        self.board.placements.iter().any(|p| !p.footprint.net_ties.is_empty())
            || self.components.iter().any(|c| c.pads.as_ref().is_some_and(|f| !f.net_ties.is_empty()))
    }
    /// Whether a pad here, on the board or in a part's own pads, sets its own
    /// zone connection ([`board::Pad::zone_connection`]).
    pub fn has_pad_zone_connections(&self) -> bool {
        let own = |f: &board::Footprint| f.pads.iter().any(|pad| pad.zone_connection.is_some());
        self.board.placements.iter().any(|p| own(&p.footprint)) || self.components.iter().any(|c| c.pads.as_ref().is_some_and(own))
    }
    /// Whether a footprint here, on the board or in a part's own pads,
    /// carries texts of its own, or a placement fields besides its reference
    /// and value.
    pub fn has_footprint_texts(&self) -> bool {
        self.board.placements.iter().any(|p| !p.footprint.texts.is_empty() || !p.fields.is_empty())
            || self.components.iter().any(|c| c.pads.as_ref().is_some_and(|f| !f.texts.is_empty()))
    }
    /// Whether a text here, a placement's reference, value, field or
    /// footprint text or a part's own footprint text, is justified to its top
    /// or bottom.
    pub fn has_vertical_justify(&self) -> bool {
        let off = |t: &board::field_text::FieldText| t.vertical != board::field_text::Vertical::Centre;
        let own = |f: &board::Footprint| f.texts.iter().any(|t| off(&t.look));
        self.board.placements.iter().any(|p| {
            p.reference_text.as_ref().is_some_and(off) || p.value_text.as_ref().is_some_and(off) || p.fields.iter().any(|f| off(&f.look)) || own(&p.footprint)
        }) || self.components.iter().any(|c| c.pads.as_ref().is_some_and(own))
    }
    /// Set the version to the one this document's content needs.
    pub fn refresh_version(&mut self) {
        self.version = self.expected_version();
    }
    /// Read a document kept inside a host's own JSON file, with the same migration and
    /// checks as [`Document::from_json`].
    pub fn from_value(value: serde_json::Value) -> Result<Self, String> {
        Self::migrated(serde_json::from_value(value).map_err(|e| e.to_string())?)
    }
    /// [`Self::from_value`] for a place that holds one kind of document, such
    /// as a host's board, which is a [`DocumentKind::Schematic`]: any other
    /// kind there is refused, not taken for one with nothing on it.
    pub fn from_value_of(value: serde_json::Value, kind: DocumentKind) -> Result<Self, String> {
        let document = Self::from_value(value)?;
        if document.kind != kind {
            return Err(format!("it holds a {:?} document, not a {kind:?} one", document.kind));
        }
        Ok(document)
    }
    /// The document as a JSON value for a host's own file, checked as
    /// [`Document::to_json`] checks it.
    pub fn to_value(&self) -> Result<serde_json::Value, String> {
        if self.feature_gone() {
            return self.at_expected_version().to_value();
        }
        self.validate()?;
        serde_json::to_value(self).map_err(|e| e.to_string())
    }
    fn migrated(mut doc: Self) -> Result<Self, String> {
        if (1..DOCUMENT_VERSION).contains(&doc.version) {
            doc.version = DOCUMENT_VERSION;
        }
        // A rule an earlier build kept is enforced once this one reads it, and
        // the document takes the version that rule needs.
        if doc.kind != DocumentKind::Wiring
            && doc.version == doc.expected_version()
            && kicad::project::custom_rules::enforce_kept(&mut doc.board)
        {
            doc.version = doc.expected_version();
        }
        doc.validate()?;
        Ok(doc)
    }
    fn expected_version(&self) -> u32 {
        if self.kind != DocumentKind::Wiring && !self.board.kept.is_empty() {
            return NEWEST_DOCUMENT_VERSION;
        }
        if self.has_net_ties() {
            return board::net_ties::NET_TIES_DOCUMENT_VERSION;
        }
        if self.components.iter().any(|c| !c.fields.is_empty()) {
            return part_fields::PART_FIELDS_DOCUMENT_VERSION;
        }
        if self.has_drawings_on([graphic::GraphicLayer::FrontCopper, graphic::GraphicLayer::BackCopper]) {
            return graphic::COPPER_DRAWINGS_DOCUMENT_VERSION;
        }
        if self.has_drawings_on([graphic::GraphicLayer::FrontMask, graphic::GraphicLayer::BackMask]) {
            return graphic::MASK_DRAWINGS_DOCUMENT_VERSION;
        }
        if self.has_drawings_on([graphic::GraphicLayer::FrontPaste, graphic::GraphicLayer::BackPaste]) {
            return graphic::PASTE_DRAWINGS_DOCUMENT_VERSION;
        }
        if self.has_vertical_justify() {
            return board::field_text::VERTICAL_JUSTIFY_DOCUMENT_VERSION;
        }
        if self.has_footprint_texts() {
            return board::footprint_texts::FOOTPRINT_TEXTS_DOCUMENT_VERSION;
        }
        if self.kind != DocumentKind::Wiring && self.board.rules.silk_clearance != 0 {
            return board::SILK_CLEARANCE_DOCUMENT_VERSION;
        }
        if self.kind != DocumentKind::Wiring && self.board.placements.iter().any(|p| p.value_text.is_some()) {
            return board::field_text::VALUE_TEXT_DOCUMENT_VERSION;
        }
        if self.kind != DocumentKind::Wiring && self.board.placements.iter().any(|p| p.reference_text.is_some()) {
            return board::field_text::REFERENCE_TEXT_DOCUMENT_VERSION;
        }
        if self.kind != DocumentKind::Wiring && self.board.rules.custom.iter().any(board::CustomRule::is_clearance) {
            return board::CLEARANCE_RULES_DOCUMENT_VERSION;
        }
        if self.kind != DocumentKind::Wiring && self.board.rules.custom.iter().any(board::CustomRule::has_conditions) {
            return board::RULE_CONDITIONS_DOCUMENT_VERSION;
        }
        if self.has_pad_zone_connections() {
            return board::PAD_ZONE_CONNECTION_DOCUMENT_VERSION;
        }
        if self.has_paste_apertures() {
            return board::PASTE_APERTURES_DOCUMENT_VERSION;
        }
        if self.generated_sheet {
            return GENERATED_SHEET_DOCUMENT_VERSION;
        }
        if self.kind != DocumentKind::Wiring && !self.board.rules.unenforced.is_empty() {
            return board::KEPT_RULES_DOCUMENT_VERSION;
        }
        if self.kind != DocumentKind::Wiring && self.board.has_declared_nets() {
            return board::DECLARED_NETS_DOCUMENT_VERSION;
        }
        if self.kind != DocumentKind::Wiring && self.board.zones.iter().any(board::zones::Zone::has_own_settings) {
            return board::zones::ZONE_SETTINGS_DOCUMENT_VERSION;
        }
        if self.all_notes().any(|note| matches!(note, note::Note::Image(_))) {
            return note::IMAGES_DOCUMENT_VERSION;
        }
        if !self.board.stackup_settings.is_default() && self.kind != DocumentKind::Wiring {
            return board::stackup::SETTINGS_DOCUMENT_VERSION;
        }
        if self.components.iter().any(|component| component.gates.iter().any(|gate| gate.reverse_mirror)) {
            return GATE_MIRROR_DOCUMENT_VERSION;
        }
        if self.has_embedded_files() {
            return EMBEDDED_FILES_DOCUMENT_VERSION;
        }
        if self.board.has_extended_constraints() && self.kind != DocumentKind::Wiring {
            return BOARD_CONSTRAINTS_DOCUMENT_VERSION;
        }
        if self.has_fitting() {
            return FITTING_DOCUMENT_VERSION;
        }
        if self.has_notes() {
            return note::NOTES_DOCUMENT_VERSION;
        }
        if self.has_mirror() {
            return MIRROR_DOCUMENT_VERSION;
        }
        if let Some(repeated) = &self.repeated_hierarchy
            && self.kind != DocumentKind::Wiring
        {
            return if repeated.is_multi_file() {
                hierarchy::repeated::MULTI_FILE_DOCUMENT_VERSION
            } else {
                hierarchy::repeated::DOCUMENT_VERSION
            };
        }
        if self.hierarchy.is_some() && self.kind != DocumentKind::Wiring {
            return hierarchy::DOCUMENT_VERSION;
        }
        if self.board.stackup.is_some() && self.kind != DocumentKind::Wiring {
            return board::stackup::DOCUMENT_VERSION;
        }
        match self.kind {
            DocumentKind::Schematic => DOCUMENT_VERSION,
            DocumentKind::Wiring => WIRING_DOCUMENT_VERSION,
            DocumentKind::Sheet => sheet::SHEET_DOCUMENT_VERSION,
        }
    }

    /// Whether a component, or a shared sheet's symbol slot, is not fitted as
    /// usual ([`Fitting`]).
    pub fn has_fitting(&self) -> bool {
        self.components.iter().any(|c| !c.fitting.is_fitted())
            || self.repeated_hierarchy.as_ref().is_some_and(|h| h.has_fitting())
    }

    /// Every note on every page: the root's, a child sheet's, each shared
    /// sheet's once.
    pub fn all_notes(&self) -> impl Iterator<Item = &note::Note> {
        self.notes
            .iter()
            .chain(self.hierarchy.iter().flat_map(|h| &h.child.notes))
            .chain(self.repeated_hierarchy.iter().flat_map(|h| h.files()).flat_map(|(f, _)| &f.notes))
    }

    /// Whether any page holds a note.
    pub fn has_notes(&self) -> bool {
        self.all_notes().next().is_some()
    }

    /// Whether a component, or a shared sheet's symbol slot, is mirrored.
    pub fn has_mirror(&self) -> bool {
        self.components.iter().any(|c| c.mirror)
            || self.repeated_hierarchy.as_ref().is_some_and(|h| h.has_mirror())
    }

    pub(crate) fn replace_board(&mut self, board: board::Board) {
        self.board = board;
        self.version = self.expected_version();
    }

    pub fn validate(&self) -> Result<(), String> {
        if self.repeated_hierarchy.is_some() {
            if self.kind == DocumentKind::Wiring {
                return Err("A wiring diagram cannot carry repeated schematic sheets".into());
            }
            if self.hierarchy.is_some() {
                return Err("A schematic cannot carry both hierarchy formats".into());
            }
        }
        if self.kind == DocumentKind::Wiring && self.hierarchy.is_some() {
            return Err("A wiring diagram cannot carry schematic hierarchy".into());
        }
        kicad::project::kept::check(&self.board.kept)?;
        if self.kind == DocumentKind::Wiring && self.board.stackup.is_some() {
            return Err("A wiring diagram cannot carry a physical stack".into());
        }
        if self.kind == DocumentKind::Wiring && !self.board.stackup_settings.is_default() {
            return Err("A wiring diagram cannot carry stackup settings".into());
        }
        // A mirror or a note needs its version; a document at that version
        // without one (its last one deleted, not yet written) reads as well.
        if self.version != self.expected_version() && !self.feature_gone() {
            return Err(format!("Unsupported document version {}", self.version));
        }
        let mut ids = BTreeSet::new();
        let mut refs = BTreeSet::new();
        for id in self
            .components
            .iter()
            .map(|c| c.id)
            .chain(self.wires.iter().map(|w| w.id))
            .chain(self.labels.iter().map(|l| l.id))
            .chain(self.board.tracks.iter().map(|t| t.id))
            .chain(self.board.vias.iter().map(|v| v.id))
            .chain(self.board.graphics.iter().map(|g| g.id))
            .chain(self.board.cutouts.iter().map(|c| c.id))
        {
            if !ids.insert(id) {
                return Err("Duplicate object ID".into());
            }
        }
        let valid = |p: Point| p.x.abs_diff(0) <= 100_000_000 && p.y.abs_diff(0) <= 100_000_000;
        if self.kind == DocumentKind::Wiring && self.has_notes() {
            return Err("A wiring diagram does not hold notes yet; notes go on a schematic".into());
        }
        for note in self.all_notes() {
            if !ids.insert(note.id()) {
                return Err("Duplicate object ID".into());
            }
            note.check(valid)?;
        }
        for c in &self.components {
            if c.reference.trim().is_empty() || !refs.insert(&c.reference) {
                return Err("Component references must be nonempty and unique".into());
            }
            if !valid(c.at) || c.rotation > 3 {
                return Err("Invalid component placement".into());
            }
            let mut gates = BTreeSet::new();
            for g in &c.gates {
                if g.gate == 0 || !gates.insert(g.gate) || !valid(g.at) || !valid(g.pivot) || g.rotation > 3 {
                    return Err("Invalid gate placement".into());
                }
            }
            let mut pins = BTreeSet::new();
            for pin in &c.symbol.pins {
                if pin.number.is_empty()
                    || !pins.insert(&pin.number)
                    || !valid(pin.at)
                    || !valid(pin.end)
                {
                    return Err("Invalid or duplicate symbol pin".into());
                }
            }
            if let Some(part) = &c.part
                && (part.key.trim().is_empty() || part.signature.trim().is_empty())
            {
                return Err("A part needs a key and a signature".into());
            }
            if let Some(pads) = &c.pads {
                pads.validate_placeable()?;
            }
            for g in &c.symbol.graphics {
                match g {
                    Graphic::Path(p) if p.iter().any(|p| !valid(*p)) => {
                        return Err("Invalid graphic coordinates".into());
                    }
                    Graphic::Circle { center, radius }
                        if !valid(*center) || !(0..=100_000_000).contains(radius) =>
                    {
                        return Err("Invalid circle".into());
                    }
                    Graphic::Text { at, size, angle, .. }
                        if !valid(*at) || !(1..=100_000_000).contains(size) || !(0..360).contains(angle) =>
                    {
                        return Err("Invalid symbol text".into());
                    }
                    _ => {}
                }
            }
        }
        for w in &self.wires {
            let points = w.points();
            if points.iter().any(|p| !valid(*p))
                || points
                    .windows(2)
                    .any(|p| p[0] == p[1] || (p[0].x != p[1].x && p[0].y != p[1].y))
            {
                return Err("Wire paths must contain nonzero orthogonal segments".into());
            }
            for (t, p) in [(&w.start, w.a), (&w.end, w.b)] {
                if let Some(t) = t
                    && self.terminal_position(t) != Some(p)
                {
                    return Err("Wire terminal attachment is missing or out of date".into());
                }
            }
        }
        for label in &self.labels {
            if let Some(t) = &label.terminal
                && self.terminal_position(t) != Some(label.at)
            {
                return Err("Net flag terminal attachment is missing or out of date".into());
            }
        }
        if self.junctions.iter().any(|p| !valid(*p))
            || self
                .labels
                .iter()
                .any(|l| l.name.trim().is_empty() || l.rotation > 3 || !valid(l.at))
        {
            return Err("Invalid junction or label".into());
        }
        if let Some(hierarchy) = &self.hierarchy {
            hierarchy.validate(self, &mut ids, valid)?;
        }
        if let Some(hierarchy) = &self.repeated_hierarchy {
            hierarchy.validate(self, &mut ids, valid)?;
        }
        if self.kind == DocumentKind::Wiring {
            self.validate_wiring()?;
        }
        if self.kind == DocumentKind::Sheet {
            self.validate_sheet()?;
        } else if self.components.iter().any(|c| c.off_board) || self.wires.iter().any(|w| w.harness) {
            return Err("Only a sheet marks parts off the board or wires as harness wires".into());
        } else if self.kind == DocumentKind::Schematic && !self.zones.is_empty() {
            return Err("A schematic places no sub-board zones".into());
        } else if self.zones.iter().any(|z| !z.members.is_empty() || !z.nets.is_empty() || !z.declared.is_empty()) {
            return Err("A wiring diagram stores only where each sub-board zone sits".into());
        }
        self.board
            .validate(&self.components.iter().map(|c| c.id).collect())?;
        Ok(())
    }
    /// A wiring diagram has no nets: every wire is a connection between two symbol pins,
    /// no pin takes more than one, and connection IDs are nonempty and unique.
    fn validate_wiring(&self) -> Result<(), String> {
        if !self.junctions.is_empty() || !self.labels.is_empty() {
            return Err("A wiring diagram has no junctions or net labels".into());
        }
        let mut ids = BTreeSet::new();
        let mut pins = BTreeSet::new();
        for w in &self.wires {
            if w.connection_id.trim().is_empty() || !ids.insert(&w.connection_id) {
                return Err("Connection IDs must be nonempty and unique".into());
            }
            let (Some(start), Some(end)) = (&w.start, &w.end) else {
                return Err(format!("Connection {} must join two pins", w.connection_id));
            };
            for t in [start, end] {
                if !pins.insert((t.component, &t.pin)) {
                    return Err(format!(
                        "{} has more than one connection; a wiring diagram pin takes one",
                        self.terminal_name(t)
                    ));
                }
            }
        }
        Ok(())
    }
    /// Rebuild electrical equivalence classes. Interior crossings do not connect
    /// unless a junction, pin, or label is explicitly present there.
    pub fn netlist(&self) -> Netlist {
        // A sub-board's nets are its own document's, and its net labels name its
        // own nets, never this board's.
        if !self.zones.is_empty() {
            return self.without_zones().netlist();
        }
        if self.schematic_hierarchy_root().is_some() {
            return self.hierarchical_netlist(None);
        }
        // On a sheet, the nets are the board's: harness wires and parts off the
        // board join none.
        let wires: Vec<&Wire> = self.wires.iter().filter(|w| !self.is_harness(w) && self.zone_of_net(w.id).is_none()).collect();
        let components: Vec<&Component> = self.components.iter().filter(|c| self.on_board(c)).collect();
        let mut points = BTreeSet::new();
        for w in &wires {
            points.extend([w.a, w.b]);
        }
        points.extend(self.junctions.iter().copied());
        points.extend(self.labels.iter().map(|l| l.at));
        for c in &components {
            points.extend(c.symbol.pins.iter().map(|p| c.pin_at(p)));
        }
        let points: Vec<_> = points.into_iter().collect();
        let index: BTreeMap<_, _> = points.iter().enumerate().map(|(i, p)| (*p, i)).collect();
        let mut groups: Vec<usize> = (0..points.len()).collect();
        fn root(g: &[usize], mut i: usize) -> usize {
            while g[i] != i {
                i = g[i];
            }
            i
        }
        fn join(g: &mut [usize], a: usize, b: usize) {
            let a = root(g, a);
            let b = root(g, b);
            g[b] = a;
        }
        for w in &wires {
            let a = index[&w.a];
            let path = w.points();
            for (i, p) in points.iter().enumerate() {
                if path.windows(2).any(|s| on_segment(*p, s[0], s[1])) {
                    join(&mut groups, a, i);
                }
            }
        }
        let mut names = BTreeMap::new();
        for l in &self.labels {
            let i = index[&l.at];
            if let Some(&other) = names.get(&l.name) {
                join(&mut groups, i, other);
            } else {
                names.insert(l.name.clone(), i);
            }
        }
        let mut nets: BTreeMap<usize, Net> = BTreeMap::new();
        for (i, p) in points.iter().enumerate() {
            nets.entry(root(&groups, i)).or_default().points.push(*p);
        }
        for l in &self.labels {
            nets.get_mut(&root(&groups, index[&l.at]))
                .unwrap()
                .labels
                .insert(l.name.clone());
        }
        for c in &components {
            for p in &c.symbol.pins {
                nets.get_mut(&root(&groups, index[&c.pin_at(p)]))
                    .unwrap()
                    .pins
                    .push(NetPin {
                        component_id: c.id,
                        reference: c.reference.clone(),
                        number: p.number.clone(),
                        electrical_type: p.electrical_type.clone(),
                    });
            }
        }
        let mut nets: Vec<_> = nets.into_values().collect();
        nets.sort_by_key(|n| n.points[0]);
        let mut diagnostics = vec![];
        for (i, n) in nets.iter_mut().enumerate() {
            n.name = n
                .labels
                .iter()
                .next()
                .cloned()
                .unwrap_or_else(|| format!("N${}", i + 1));
            if n.labels.len() > 1 {
                diagnostics.push(format!(
                    "{}: conflicting labels {}",
                    n.name,
                    n.labels.iter().cloned().collect::<Vec<_>>().join(", ")
                ));
            }
            if n.pins.len() == 1 {
                diagnostics.push(format!(
                    "{}.{} has no other connected pin",
                    n.pins[0].reference, n.pins[0].number
                ));
            }
            if n.pins
                .iter()
                .filter(|p| p.electrical_type == "output")
                .count()
                > 1
            {
                diagnostics.push(format!("{}: multiple output pins", n.name));
            }
        }
        Netlist {
            version: 1,
            nets,
            diagnostics,
            references: self.components.iter().map(|c| (c.id, c.reference.clone())).collect(),
            values: self.components.iter().map(|c| (c.id, c.value.clone())).collect(),
        }
    }
}
/// Sorts IDs such as `W2` before `W10`.
fn id_order(id: &str) -> (&str, u64, &str) {
    let prefix = id.trim_end_matches(|c: char| c.is_ascii_digit());
    (prefix, id[prefix.len()..].parse().unwrap_or(0), id)
}
/// The box a symbol covers turned by `rotation` quarter turns about its origin: its
/// pins end to end, its paths, circles and text anchors. A symbol with nothing in
/// it covers its origin.
fn symbol_extent(symbol: &Symbol, rotation: u8) -> (Point, Point) {
    let mut points = vec![Point::default()];
    for pin in &symbol.pins {
        points.extend([pin.at, pin.end]);
    }
    for g in &symbol.graphics {
        match g {
            Graphic::Path(path) => points.extend(path.iter().copied()),
            Graphic::Circle { center, radius } => points.extend([
                Point::new(center.x - radius, center.y - radius),
                Point::new(center.x + radius, center.y + radius),
            ]),
            Graphic::Text { at, .. } => points.push(*at),
        }
    }
    let turned: Vec<Point> = points.into_iter().map(|p| p.rotate(rotation)).collect();
    let lo = Point::new(
        turned.iter().map(|p| p.x).min().unwrap_or(0),
        turned.iter().map(|p| p.y).min().unwrap_or(0),
    );
    let hi = Point::new(
        turned.iter().map(|p| p.x).max().unwrap_or(0),
        turned.iter().map(|p| p.y).max().unwrap_or(0),
    );
    (lo, hi)
}
/// A CSV field, quoted (inner quotes doubled) when it holds a comma, a quote
/// or a line break: the one rule for the crate's CSVs (the BOM here, the
/// fabrication pick-and-place and parts BOM).
pub(crate) fn csv_field(text: &str) -> String {
    if text.contains([',', '"', '\n', '\r']) {
        format!("\"{}\"", text.replace('"', "\"\""))
    } else {
        text.into()
    }
}
pub fn on_segment(p: Point, a: Point, b: Point) -> bool {
    (a.x == b.x && p.x == a.x && p.y >= a.y.min(b.y) && p.y <= a.y.max(b.y))
        || (a.y == b.y && p.y == a.y && p.x >= a.x.min(b.x) && p.x <= a.x.max(b.x))
}
#[derive(Clone, Debug, Default, Serialize, Deserialize)]
pub struct Net {
    pub name: String,
    pub labels: BTreeSet<String>,
    pub pins: Vec<NetPin>,
    pub points: Vec<Point>,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NetPin {
    pub component_id: Uuid,
    pub reference: String,
    pub number: String,
    pub electrical_type: String,
}
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Netlist {
    pub version: u32,
    pub nets: Vec<Net>,
    pub diagnostics: Vec<String>,
    /// Every part's reference, on a net or not, so a check can name a part
    /// none of whose pins is wired.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub references: BTreeMap<Uuid, String>,
    /// Every part's value, by component, so a check can draw a value the
    /// board shows.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub values: BTreeMap<Uuid, String>,
}

/// Snapshot history: one transaction per gesture; no filesystem or UI dependency.
/// Defaults to a document, and also serves the symbol and footprint editors.
pub struct History<T = Document> {
    undo: Vec<T>,
    redo: Vec<T>,
}
impl<T> Default for History<T> {
    fn default() -> Self {
        Self { undo: Vec::new(), redo: Vec::new() }
    }
}
impl<T: PartialEq> History<T> {
    pub fn record(&mut self, before: T, after: &T) {
        if &before != after {
            self.undo.push(before);
            if self.undo.len() > 100 {
                self.undo.remove(0);
            }
            self.redo.clear();
        }
    }
    pub fn undo(&mut self, doc: &mut T) {
        if let Some(previous) = self.undo.pop() {
            self.redo.push(std::mem::replace(doc, previous));
        }
    }
    pub fn redo(&mut self, doc: &mut T) {
        if let Some(next) = self.redo.pop() {
            self.undo.push(std::mem::replace(doc, next));
        }
    }
    pub fn can_undo(&self) -> bool {
        !self.undo.is_empty()
    }
    pub fn can_redo(&self) -> bool {
        !self.redo.is_empty()
    }
}
