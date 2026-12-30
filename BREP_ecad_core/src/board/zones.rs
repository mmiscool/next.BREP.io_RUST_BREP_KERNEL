//! Copper zones: a polygon on one copper layer, given to one net, and FILLED with
//! copper wherever the board's rules allow it — a ground pour.
//!
//! # The fill rule
//!
//! The fill of a zone on layer `L` for net `N` is the zone's polygon
//!
//! * inside the board outline by at least [`DesignRules::edge_clearance`](crate::board::DesignRules::edge_clearance);
//! * minus a clearance round every piece of copper on `L` that is NOT on `N` —
//!   pads, tracks and vias of other nets, and copper that carries no net at all
//!   (an unrouted stub, a mechanical pad). The clearance is the larger of `N`'s net
//!   class's and that copper's ([`DesignRules::clearance_between`](crate::board::DesignRules::clearance_between); netless copper
//!   is Default);
//! * minus the board's hole-to-copper clearance around each foreign drill or
//!   slot, measured from the drilled edge on every copper layer it crosses;
//! * minus the fill of each higher-priority zone on `L` of another net (solved
//!   first, in `Board::zone_fill_order`; ground it leaves inside its outline
//!   goes to this zone, as KiCad 10 fills), kept clear by the larger of the two nets'
//!   class clearances and this zone's own clearance. Native zones without explicit
//!   priorities on their layer give precedence to drawing order;
//! * with same-net copper joined as follows — a track and a via of `N` are
//!   SOLID: the fill runs over them, and so is a surface-mount pad of `N` unless
//!   the zone relieves every pad ([`PadConnection::Every`]), and every pad of `N`
//!   in a zone joined solid ([`PadConnection::Solid`]). Otherwise a through-hole pad
//!   of `N`, and in such a zone a surface-mount pad too, gets a THERMAL RELIEF: a gap of [`Zone::thermal_gap`] (at least `N`'s class clearance) all
//!   round it, bridged by up to four straight spokes, [`Zone::spoke_width`] wide:
//!   on the diagonals for a round pad and left, right, up and down for any other,
//!   as KiCad lays them by default, each starting at the pad's drilled edge so the
//!   hole is left open. A spoke is laid only where the fill is there to
//!   meet it, so [`Thermal::spokes`] counts spokes that connect;
//! * opened by [`Zone::min_width`]: every part of the fill narrower than that is
//!   dropped (erode by half the width, grow back by half), before the spokes go
//!   in so a spoke is never eroded away;
//! * with its ISLANDS removed: once some piece of the fill touches copper of
//!   `N`, every separate piece that touches none is dropped. A fill no piece of
//!   which touches copper of `N` is kept whole, as KiCad 9 and 10 keep it.
//!
//! A via with no net of its own whose centre is inside the zone's polygon is taken
//! as a STITCHING via of the zone's net rather than as copper to keep clear of —
//! a via dropped into a ground pour is there to join it to the other side.
//! Which net a netless via stitches is decided ONCE for the board, per copper
//! island, before any zone is filled: the nets of every zone that holds one of
//! the island's vias. One net, and the island is that net's. Two or more — a
//! via where a GND pour on one side and a VCC pour on the other overlap — and it
//! is stitched to NONE: each fill keeps clear of it, as of any other copper, and
//! the fill report and the design rule check both name it
//! ([`Board::contested_vias`]). Stitched to both, the plated barrel would join
//! the two fills and the Gerbers would carry the short.
//!
//! # How it is computed
//!
//! On a square grid of [`PITCH`] (finer when the clearance is small), each sample
//! holds how far it is INSIDE the fill region: the least of its distance inside
//! the zone, inside the outline less the edge clearance, and its distance from
//! each piece of other-net copper less the clearance. The fill's boundary is that
//! function's zero contour, traced by marching squares with the crossing on each
//! grid edge interpolated — so an edge round a pad is a smooth curve and not a
//! staircase — and every ring is simplified to within [`SIMPLIFY`]. The contour is
//! taken at [`Self`]'s margin rather than at zero, so what interpolation and
//! simplification can cost is paid out of the fill and never out of the
//! clearance: a fill measured from its Gerber is never nearer other copper than
//! the rule.
//!
//! # When it is filled
//!
//! On demand ([`Board::fill_zones`], the board's Fill zones action) and by the
//! board view's design rule check, which refills before it checks. NOT on every
//! edit: the fill is the costliest thing on a board after the autorouter, and a
//! drag is sixty edits a second. What was filled is STORED in the zone, so the
//! Gerbers, the 3D view and the STEP export all draw the copper the user saw; the
//! fabrication export refills a copy first, so a stale fill is never what is
//! sent to be made.
use super::{Board, CopperItem, CopperRef, Connectivity, Pad, Shape, polygon_contains, point_segment_distance};
use crate::{Document, Netlist, Point, Uuid};
use serde::{Deserialize, Serialize};
use super::profile::{ProfileBoundary, ProfileSegment, refill::ProfileFill, sample_segments};
use std::collections::{BTreeMap, BTreeSet, HashMap};

/// A thermal relief's default gap round a through-hole pad: KiCad's 0.5 mm.
pub const DEFAULT_THERMAL_GAP: i32 = 500;
/// A thermal spoke's default width: KiCad's 0.5 mm.
pub const DEFAULT_SPOKE_WIDTH: i32 = 500;
/// The narrowest fill kept by default: KiCad's 0.25 mm.
pub const DEFAULT_MIN_WIDTH: i32 = 250;
/// The fill grid's pitch in micrometres, unless the clearance asks for a finer one.
pub const PITCH: i32 = 50;
/// How far, in micrometres, a simplified fill edge may stray from the traced one.
pub const SIMPLIFY: f64 = 2.;
/// How far apart, in micrometres, the traced fill is checked along each of its
/// segments against the clearance it must keep.
const CHECK_STEP: f64 = 10.;
/// How far inside the clearance a checked point must be, in micrometres: a point
/// rounded to whole micrometres lies up to 0.71 off its segment, and the field
/// bends by at most 0.13 between two points [`CHECK_STEP`] apart.
const CHECK_SLACK: f64 = 1.;
/// How many passes pay a short point only what it lacks (and [`PAY_SLACK`] more)
/// before the samples round one still short pay the whole margin.
const PAY_PASSES: u32 = 2;
/// How many passes after those pay the whole margin round a point still short,
/// one more sample out each pass, before the whole zone pays it.
const LOCAL_PASSES: u32 = 4;
/// What a short point's samples pay beyond what it lacks, in micrometres.
const PAY_SLACK: f32 = 0.5;
/// How far inside the fill region the contour is taken where the check finds
/// nothing nearer the rule, in micrometres: past [`CHECK_SLACK`] by the rounding
/// to whole micrometres, so a straight edge is not taken for a short one.
const TRACE_MARGIN: f32 = 2.;
/// The most grid samples one zone's fill takes; a bigger zone gets a coarser grid.
const MAX_SAMPLES: usize = 12_000_000;

fn default_thermal_gap() -> i32 {
    DEFAULT_THERMAL_GAP
}
fn default_spoke_width() -> i32 {
    DEFAULT_SPOKE_WIDTH
}
fn default_min_width() -> i32 {
    DEFAULT_MIN_WIDTH
}

/// A copper zone: an outline on one copper layer, the net it pours, and the copper
/// its last fill made.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Zone {
    pub id: Uuid,
    /// The net the zone pours, by name.
    pub net: String,
    pub layer: u8,
    /// Explicit pour priority. Higher values win; equal explicit priorities
    /// are ordered by descending zone ID, as in a KiCad board.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub priority: Option<u32>,
    /// Closed outline polygon, in board micrometres.
    pub outline: Vec<Point>,
    /// Gap round a relieved pad of the zone's net, bridged by spokes.
    #[serde(default = "default_thermal_gap")]
    pub thermal_gap: i32,
    #[serde(default = "default_spoke_width")]
    pub spoke_width: i32,
    /// Fill narrower than this is dropped.
    #[serde(default = "default_min_width")]
    pub min_width: i32,
    /// Which pads of the zone's own net are joined by thermal reliefs.
    #[serde(default, skip_serializing_if = "is_default")]
    pub pad_connection: PadConnection,
    /// The zone's own clearance to other copper. The fill keeps the larger of
    /// it and the clearance the net classes ask for, as KiCad does.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub clearance: Option<i32>,
    /// The copper the last fill made. Empty until the zone is filled.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub fill: Vec<FillPiece>,
}

/// The format version of a document holding a zone with its own clearance
/// or pad connection: newer than every other, so an earlier build, which
/// would fill it nearer other copper than it asks, refuses the file.
pub const ZONE_SETTINGS_DOCUMENT_VERSION: u32 = 19;

/// Whether the zone carries a setting [`ZONE_SETTINGS_DOCUMENT_VERSION`] needs.
impl Zone {
    pub fn has_own_settings(&self) -> bool {
        self.clearance.is_some() || self.pad_connection != PadConnection::ThroughHole
    }
}

/// How a zone's fill joins the pads of its own net: by thermal reliefs, or
/// solid.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PadConnection {
    /// Through-hole pads by thermal reliefs, surface-mount pads solid: the
    /// native fill, and KiCad's `thru_hole_only`.
    #[default]
    ThroughHole,
    /// Every pad by thermal reliefs, surface-mount pads too: KiCad's default
    /// connection, kept as a KiCad zone was read.
    Every,
    /// Every pad solid, with no relief: the fill runs over the pad as over a
    /// track (KiCad's `yes`).
    Solid,
}

/// A pad's own connection to the zones of its net, in place of each zone's
/// ([`Pad::zone_connection`]): KiCad's pad `zone_connect` 0 to 3.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum PadZoneConnection {
    /// Not joined: the fill keeps clear of the pad (KiCad's 0).
    None,
    /// By thermal reliefs (1).
    Thermal,
    /// Solid, the fill running over the pad (2).
    Solid,
    /// By thermal reliefs if the pad is drilled, solid if not (3).
    ThroughHoleThermal,
}

impl PadZoneConnection {
    /// KiCad's number for it.
    pub fn kicad(self) -> u8 {
        match self {
            Self::None => 0,
            Self::Thermal => 1,
            Self::Solid => 2,
            Self::ThroughHoleThermal => 3,
        }
    }
    /// The connection KiCad's number names.
    pub fn from_kicad(number: &str) -> Option<Self> {
        match number {
            "0" => Some(Self::None),
            "1" => Some(Self::Thermal),
            "2" => Some(Self::Solid),
            "3" => Some(Self::ThroughHoleThermal),
            _ => None,
        }
    }
}

/// How a zone's fill meets a pad of its net.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Join {
    /// Kept clear of, as copper of no net it joins.
    Apart,
    /// Relieved by spokes.
    Relieved,
    /// Run over.
    Solid,
}

/// The pad's own connection when it has one, else the zone's.
fn join(zone: &Zone, pad: &Pad) -> Join {
    let drilled = pad.drill.is_some();
    match (pad.zone_connection, zone.pad_connection) {
        (Some(PadZoneConnection::None), _) => Join::Apart,
        (Some(PadZoneConnection::Thermal), _) | (None, PadConnection::Every) => Join::Relieved,
        (Some(PadZoneConnection::ThroughHoleThermal), _) | (None, PadConnection::ThroughHole) if drilled => Join::Relieved,
        _ => Join::Solid,
    }
}

fn is_default<T: Default + PartialEq>(value: &T) -> bool {
    *value == T::default()
}

impl Zone {
    pub fn new(net: &str, layer: u8, outline: Vec<Point>) -> Self {
        Self {
            id: Uuid::new_v4(),
            net: net.to_owned(),
            layer,
            priority: None,
            outline,
            thermal_gap: DEFAULT_THERMAL_GAP,
            spoke_width: DEFAULT_SPOKE_WIDTH,
            min_width: DEFAULT_MIN_WIDTH,
            pad_connection: PadConnection::ThroughHole,
            clearance: None,
            fill: vec![],
        }
    }
    /// Filled copper area in square micrometres.
    pub fn fill_area(&self) -> f64 {
        // `+ 0.`: an empty float sum is -0.0, which read "-0.0 mm²".
        self.fill.iter().map(FillPiece::area).sum::<f64>() + 0.
    }
    pub(super) fn validate(&self, layer_count: u8) -> Result<(), String> {
        let valid = |p: &Point| p.x.abs_diff(0) <= 100_000_000 && p.y.abs_diff(0) <= 100_000_000;
        if self.layer >= layer_count {
            return Err("A zone is on a copper layer the board does not have".into());
        }
        if self.net.trim().is_empty() {
            return Err("A zone needs a net".into());
        }
        if self.outline.len() < 3 || !self.outline.iter().all(valid) || ring_area(&self.outline) == 0. {
            return Err("A zone's outline needs at least three points enclosing an area".into());
        }
        let size = |v: i32| (1..=100_000_000).contains(&v);
        if !size(self.thermal_gap) || !size(self.spoke_width) || !size(self.min_width) {
            return Err("A zone's thermal gap, spoke width and minimum width must be positive".into());
        }
        if self.clearance.is_some_and(|c| !(0..=100_000_000).contains(&c)) {
            return Err("A zone's own clearance must be between 0 and 100 m".into());
        }
        for piece in &self.fill {
            if let Some(profile) = &piece.profile {
                if !piece.outer.is_empty() || !piece.holes.is_empty() || !profile.valid() {
                    return Err("A zone's curved fill has an invalid ring".into());
                }
            } else if piece.polygon_rings().any(|ring| ring.len() < 3 || !ring.iter().all(valid)) {
                return Err("A zone's fill has a ring of fewer than three valid points".into());
            }
        }
        Ok(())
    }
}

/// One connected piece of a zone's fill: its outer ring and the holes in it.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct FillPiece {
    pub outer: Vec<Point>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub holes: Vec<Vec<Point>>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub(super) profile: Option<ProfileFill>,
}
impl FillPiece {
    pub fn polygon(outer: Vec<Point>, holes: Vec<Vec<Point>>) -> Self {
        Self { outer, holes, profile: None }
    }

    fn polygon_rings(&self) -> impl Iterator<Item = &[Point]> {
        std::iter::once(self.outer.as_slice()).chain(self.holes.iter().map(Vec::as_slice))
    }

    pub fn analytic_rings(&self) -> Option<Vec<Vec<ProfileSegment>>> {
        self.profile.as_ref().map(ProfileFill::segments)
    }

    pub fn hole_count(&self) -> usize {
        self.profile.as_ref().map_or(self.holes.len(), ProfileFill::hole_count)
    }

    pub fn vertex_count(&self) -> usize {
        self.profile.as_ref().map_or_else(|| self.polygon_rings().map(<[Point]>::len).sum(), ProfileFill::vertex_count)
    }

    pub(crate) fn analytic_cut_ins(&self) -> Result<Option<Vec<ProfileSegment>>, String> {
        self.profile.as_ref().map(ProfileFill::fractured).transpose()
    }

    pub fn display_rings(&self) -> Vec<std::borrow::Cow<'_, [Point]>> {
        match self.analytic_rings() {
            Some(rings) => rings.iter().map(|ring| std::borrow::Cow::Owned(sample_segments(ring))).collect(),
            None => self.polygon_rings().map(std::borrow::Cow::Borrowed).collect(),
        }
    }

    pub(super) fn marker(&self) -> Point {
        self.profile.as_ref().map_or_else(|| self.outer[0], |profile| {
            let p = profile.start();
            Point::new((p.x / 1000.).round() as i32, (p.y / 1000.).round() as i32)
        })
    }

    /// Whether `p` is copper of this piece: inside the outer ring and in no hole.
    pub fn contains(&self, p: Point) -> bool {
        if let Some(profile) = &self.profile { return profile.contains(p.into()); }
        polygon_contains(&self.outer, p) && !self.holes.iter().any(|h| polygon_contains(h, p))
    }
    /// Every edge of every ring.
    pub fn edges(&self) -> impl Iterator<Item = (Point, Point)> + '_ {
        std::iter::once(&self.outer)
            .chain(&self.holes)
            .flat_map(|ring| (0..ring.len()).map(move |i| (ring[i], ring[(i + 1) % ring.len()])))
    }
    /// Area in square micrometres.
    pub fn area(&self) -> f64 {
        if let Some(profile) = &self.profile { return profile.area(); }
        ring_area(&self.outer).abs() - self.holes.iter().map(|h| ring_area(h).abs()).sum::<f64>()
    }
    pub fn bounds(&self) -> (Point, Point) {
        if let Some(profile) = &self.profile { return profile.bounds(); }
        super::bounds_of(&self.outer).unwrap_or_default()
    }
    /// The gap between this piece and a copper shape; zero when they touch or overlap.
    pub fn distance(&self, shape: &Shape) -> f64 {
        if let Some(profile) = &self.profile { return profile.distance(shape); }
        if self.contains(shape.center()) {
            return 0.;
        }
        self.edges()
            .map(|(a, b)| Shape::segment(a, b, 0).distance(shape))
            .fold(f64::INFINITY, f64::min)
    }
    /// Whether a copper shape touches or overlaps this piece, to within 0.5 µm:
    /// [`Self::distance`] `<= 0.5`, without measuring the edges that are nowhere
    /// near it. The board view asks this for every item on the zone's layer on
    /// every frame, so it pays for the edges beside the shape and no others.
    pub fn touches(&self, shape: &Shape) -> bool {
        if let Some(profile) = &self.profile { return profile.touches(shape); }
        let (lo, hi) = shape.bounds();
        let near = |a: Point, b: Point| {
            a.x.min(b.x) <= hi.x + 1 && a.x.max(b.x) >= lo.x - 1 && a.y.min(b.y) <= hi.y + 1 && a.y.max(b.y) >= lo.y - 1
        };
        self.edges()
            .any(|(a, b)| near(a, b) && Shape::segment(a, b, 0).distance(shape) <= 0.5)
            || self.contains(shape.center())
    }
    /// The gap between two pieces; zero when they touch or overlap.
    pub fn distance_to_piece(&self, other: &FillPiece) -> f64 {
        if self.profile.is_some() || other.profile.is_some() {
            return super::profile::fill_gap(self, other);
        }
        if other.outer.first().is_some_and(|p| self.contains(*p))
            || self.outer.first().is_some_and(|p| other.contains(*p))
        {
            return 0.;
        }
        let (min, max) = other.bounds();
        let mut best = f64::INFINITY;
        for (a, b) in self.edges() {
            let edge = Shape::segment(a, b, 0);
            let (e0, e1) = edge.bounds();
            let far = f64::from((min.x - e1.x).max(e0.x - max.x).max(min.y - e1.y).max(e0.y - max.y));
            if far >= best {
                continue;
            }
            for (c, d) in other.edges() {
                best = best.min(edge.distance(&Shape::segment(c, d, 0)));
            }
        }
        best
    }
}

/// The signed area of a ring in square micrometres, positive when it
/// turns from +x towards +y.
pub fn ring_area(ring: &[Point]) -> f64 {
    let mut sum = 0i128;
    for i in 0..ring.len() {
        let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
        sum += i128::from(a.x) * i128::from(b.y) - i128::from(b.x) * i128::from(a.y);
    }
    sum as f64 / 2.
}

/// A relieved pad of a zone's net and the spokes that join it to the fill.
#[derive(Clone, Debug, PartialEq)]
pub struct Thermal {
    pub owner: CopperRef,
    pub at: Point,
    /// Spokes laid, 0 to 4. Zero means the zone does not reach the pad.
    pub spokes: u8,
}

/// What one zone's fill did.
#[derive(Clone, Debug, PartialEq)]
pub struct ZoneReport {
    pub zone: Uuid,
    pub pieces: usize,
    /// Filled area in square micrometres.
    pub area: f64,
    /// Pieces dropped because they touched no copper of the zone's net.
    pub islands_removed: usize,
    pub thermals: Vec<Thermal>,
    /// The grid pitch the fill was computed on, in micrometres.
    pub pitch: i32,
    /// Why the zone has no fill at all, when it has none.
    pub empty_because: Option<String>,
    /// A failed refill leaves the former fill in place.
    pub error: Option<String>,
    /// Netless vias inside this zone that it did NOT stitch, because a zone of
    /// another net holds them too: each via's centre and the other nets.
    pub unstitched: Vec<(Point, Vec<String>)>,
}

/// A via with no net that zones of more than one net hold, and which is therefore
/// stitched to none of them.
#[derive(Clone, Debug, PartialEq)]
pub struct ContestedVia {
    /// Index into [`Board::vias`].
    pub via: usize,
    pub at: Point,
    /// Every net whose zones hold a via of this via's copper island, in order.
    pub nets: Vec<String>,
    /// The zones that hold THIS via, by index into [`Board::zones`].
    pub zones: Vec<usize>,
}

/// Which net each netless copper island is stitched to, decided once for the
/// board: the island's vias, the zones whose polygon holds one of them on a
/// layer the via reaches, and those zones' nets. `conn` is the connectivity
/// WITHOUT any fill.
pub(super) struct Stitching {
    /// The island's net, where exactly one net's zones hold its vias.
    net: HashMap<usize, String>,
    /// Every net claiming each island that more than one net claims.
    contested: BTreeMap<usize, BTreeSet<String>>,
}
impl Stitching {
    pub(super) fn net(&self, island: usize) -> Option<&str> {
        self.net.get(&island).map(String::as_str)
    }
}
fn holds(zone: &Zone, item: &CopperItem) -> bool {
    item.layers.0 <= zone.layer && zone.layer <= item.layers.1 && polygon_contains(&zone.outline, item.shape.center())
}
pub(super) fn stitching(board: &Board, conn: &Connectivity) -> Stitching {
    let mut claims: BTreeMap<usize, BTreeSet<String>> = BTreeMap::new();
    for (i, item) in conn.items.iter().enumerate() {
        let island = conn.islands[i];
        if !matches!(item.owner, CopperRef::Via(_)) || !conn.island_nets[island].is_empty() {
            continue;
        }
        for zone in board.zones.iter().filter(|z| holds(z, item)) {
            claims.entry(island).or_default().insert(zone.net.clone());
        }
    }
    let mut out = Stitching { net: HashMap::new(), contested: BTreeMap::new() };
    for (island, nets) in claims {
        if nets.len() == 1 {
            out.net.insert(island, nets.into_iter().next().unwrap());
        } else {
            out.contested.insert(island, nets);
        }
    }
    out
}

impl Document {
    /// Fill every zone of the board against the schematic's nets.
    pub fn fill_zones(&mut self) -> Vec<ZoneReport> {
        let netlist = self.netlist();
        self.board.fill_zones(&netlist)
    }
}

impl Board {
    /// The net each copper island with no net (in `conn`, the connectivity
    /// WITHOUT any fill) is stitched to: the one net whose zones hold its vias.
    /// The fill joins such an island to that net ([`Self::try_fill_zones`]).
    pub(crate) fn stitched_nets(&self, conn: &Connectivity) -> HashMap<usize, String> {
        stitching(self, conn).net
    }
    pub(crate) fn explicit_zone_priorities(&self, layer: u8) -> bool {
        self.zones.iter().any(|zone| zone.layer == layer && zone.priority.is_some())
    }

    /// Refill every zone and return its report in drawing order.
    pub fn fill_zones(&mut self, netlist: &Netlist) -> Vec<ZoneReport> {
        self.try_fill_zones(netlist).unwrap_or_else(|error| self.unfilled_reports(&error))
    }

    /// What [`Self::fill_zones`] says when the refill fails: each zone keeps the
    /// fill it had, and carries the error.
    pub(super) fn unfilled_reports(&self, error: &str) -> Vec<ZoneReport> {
        self.zones.iter().map(|zone| ZoneReport {
            zone: zone.id, pieces: zone.fill.len(), area: zone.fill.iter().map(FillPiece::area).sum(),
            islands_removed: 0, thermals: vec![], pitch: PITCH,
            empty_because: None, error: Some(error.to_owned()), unstitched: vec![],
        }).collect()
    }

    /// Refill atomically. Fabrication uses the result so it can report a failed
    /// analytic setback instead of sending a partial or stale pour to the mill.
    pub fn try_fill_zones(&mut self, netlist: &Netlist) -> Result<Vec<ZoneReport>, String> {
        if self.zones.is_empty() {
            return Ok(vec![]);
        }
        let profile = self.curved_boundary()?;
        let conn = self.connectivity_of(netlist, false);
        let stitch = stitching(self, &conn);
        let drills = self.drills(&conn, &stitch);
        // A zone reads only the fills of zones on its own layer, and the fill
        // order takes the layers one after another: each layer is solved on its
        // own, and the layers at once where threads are to be had. The fills
        // are the same either way, and the first refusal in fill order is the
        // one returned.
        let order = self.zone_fill_order();
        let layers: Vec<&[usize]> = order.chunk_by(|&a, &b| self.zones[a].layer == self.zones[b].layer).collect();
        let solve_layer = |zones: &[usize]| -> Result<Vec<(usize, (Vec<FillPiece>, ZoneReport))>, String> {
            let mut solved: Vec<Option<(Vec<FillPiece>, ZoneReport)>> = vec![None; self.zones.len()];
            for &index in zones {
                let above = solved_fills(&solved);
                let fill = self.solve_zone(profile.as_ref(), &conn, &stitch, &drills, index, &above)?;
                solved[index] = Some(fill);
            }
            Ok(zones.iter().map(|&index| (index, solved[index].take().expect("every zone of the layer is solved"))).collect())
        };
        let mut solved: Vec<Option<(Vec<FillPiece>, ZoneReport)>> = vec![None; self.zones.len()];
        for layer in in_parallel(&layers, fill_workers(layers.len()), |zones| solve_layer(zones)) {
            for (index, fill) in layer? {
                solved[index] = Some(fill);
            }
        }
        Ok(self.take_fills(solved.into_iter().map(|fill| fill.expect("every zone is solved")).collect()))
    }

    /// The order zones are solved in: on each layer, every zone after the zones
    /// of other nets that take precedence over it, whose fills it keeps clear
    /// of. With explicit priorities the highest (then the larger UUID) comes
    /// first, as [`trace_zone`] ranks them; without, drawing order.
    pub(super) fn zone_fill_order(&self) -> Vec<usize> {
        let explicit: BTreeSet<u8> = self.zones.iter().filter(|zone| zone.priority.is_some()).map(|zone| zone.layer).collect();
        let mut order: Vec<usize> = (0..self.zones.len()).collect();
        order.sort_by(|&a, &b| {
            let (za, zb) = (&self.zones[a], &self.zones[b]);
            za.layer.cmp(&zb.layer).then_with(|| {
                if explicit.contains(&za.layer) {
                    (zb.priority.unwrap_or(0), zb.id).cmp(&(za.priority.unwrap_or(0), za.id))
                } else {
                    a.cmp(&b)
                }
            })
        });
        order
    }

    /// One zone's refill, from the board as it stands and `above`, the new
    /// fill of each zone solved before it (by zone index; empty for the rest):
    /// [`Self::try_fill_zones`] solves every zone this way, in
    /// [`Self::zone_fill_order`], before it changes any, and so does the design
    /// rule check's job a zone at a time.
    pub(super) fn solve_zone(
        &self,
        profile: Option<&ProfileBoundary>,
        conn: &Connectivity,
        stitch: &Stitching,
        drills: &[super::drill_clearance::Drill<'_>],
        index: usize,
        above: &[&[FillPiece]],
    ) -> Result<(Vec<FillPiece>, ZoneReport), String> {
        Ok(match profile {
            Some(profile) => {
                let (pieces, report) = solve_profile_zone(self, conn, stitch, drills, profile, index, above)?;
                let fill = pieces.into_iter().map(|piece| FillPiece { profile: Some(piece), ..FillPiece::default() }).collect();
                (fill, report)
            }
            None => fill_zone(self, conn, stitch, drills, index, above),
        })
    }

    /// Put every zone's solved fill in place, in order, and return the reports.
    pub(super) fn take_fills(&mut self, solved: Vec<(Vec<FillPiece>, ZoneReport)>) -> Vec<ZoneReport> {
        self.zones.iter_mut().zip(solved).map(|(zone, (fill, report))| {
            zone.fill = fill;
            report
        }).collect()
    }
    /// Whether any zone's fill differs from what a fill now would make.
    pub fn zones_stale(&self, netlist: &Netlist) -> bool {
        if self.zones.is_empty() {
            return false;
        }
        let mut fresh = self.clone();
        fresh.try_fill_zones(netlist).is_err() || fresh.zones != self.zones
    }
    /// The vias with no net that zones of two or more nets hold, which the fill
    /// therefore stitches to none of them, in the order of [`Board::vias`].
    pub fn contested_vias(&self, netlist: &Netlist) -> Vec<ContestedVia> {
        if self.zones.is_empty() {
            return vec![];
        }
        let conn = self.connectivity_of(netlist, false);
        let stitch = stitching(self, &conn);
        let mut out = vec![];
        for (i, item) in conn.items.iter().enumerate() {
            let CopperRef::Via(via) = item.owner else { continue };
            let Some(nets) = stitch.contested.get(&conn.islands[i]) else { continue };
            let zones: Vec<usize> = (0..self.zones.len()).filter(|&z| holds(&self.zones[z], item)).collect();
            if !zones.is_empty() {
                out.push(ContestedVia { via, at: item.shape.center(), nets: nets.iter().cloned().collect(), zones });
            }
        }
        out
    }
    /// A design rule finding for each contested via ([`Self::contested_vias`]),
    /// naming it by where it is and the zones that hold it.
    pub(super) fn stitching_findings(&self, netlist: &Netlist) -> Vec<super::Violation> {
        self.contested_vias(netlist)
            .into_iter()
            .map(|c| {
                let zones: Vec<String> = c.zones.iter().map(|&z| describe(&self.zones[z], self.layer_count)).collect();
                let own: BTreeSet<&str> = c.zones.iter().map(|&z| self.zones[z].net.as_str()).collect();
                let others: Vec<&str> = c.nets.iter().map(String::as_str).filter(|n| !own.contains(n)).collect();
                // Held by zones of both nets itself, or by one net's zone and
                // joined by copper to a via another net's zone holds.
                let place = if others.is_empty() {
                    format!("is in both the {}", zones.join(" and the "))
                } else {
                    format!(
                        "is in the {}, and copper joins it to a via in a {} zone",
                        zones.join(" and the "),
                        others.join(" and ")
                    )
                };
                super::Violation {
                    kind: super::ViolationKind::Stitching,
                    message: format!(
                        "Via at {:.2}, {:.2} mm has no net and {place}: it is stitched to none of them, \
                         because that would short {}. Give it a net, or keep it in one net's zones",
                        f64::from(c.at.x) / 1000.,
                        f64::from(c.at.y) / 1000.,
                        c.nets.join(" to ")
                    ),
                    at: c.at,
                }
            })
            .collect()
    }
}

/// What the field at a sample is made of: the copper to keep clear of, and the
/// pads to relieve.
enum Obstacle {
    /// Other-net copper: keep `clearance` from the shape.
    Keep(Shape, f64),
    /// A drill or slot: measure from the hole edge on every layer it reaches.
    Drill(Shape, f64),
    /// An outline taken whole (a keepout rule area, a board cutout): keep
    /// `clearance` from it.
    Zone(Vec<Point>, f64),
    /// The fill of a zone of another net that takes precedence (an index into
    /// the zone's [`FillIndex`]es): keep `clearance` from its copper.
    Fill(usize, f64),
}

/// The points a margin inside each convex corner of a closed outline, the margin
/// from `margin_at` the corner, as far from both of its sides.
fn square_corners(outline: &[Point], margin_at: impl Fn(Point) -> f64) -> Vec<Point> {
    let n = outline.len();
    let signed: f64 = (0..n)
        .map(|i| {
            let (a, b) = (outline[i], outline[(i + 1) % n]);
            f64::from(a.x) * f64::from(b.y) - f64::from(b.x) * f64::from(a.y)
        })
        .sum();
    let turn = signed.signum();
    let mut corners = vec![];
    for i in 0..n {
        let (prev, c, next) = (outline[(i + n - 1) % n], outline[i], outline[(i + 1) % n]);
        let (ax, ay) = (f64::from(c.x - prev.x), f64::from(c.y - prev.y));
        let (bx, by) = (f64::from(next.x - c.x), f64::from(next.y - c.y));
        let (la, lb) = (ax.hypot(ay), bx.hypot(by));
        if la == 0. || lb == 0. || (ax * by - ay * bx) * turn <= 0. {
            continue;
        }
        // The inward normals of the two sides, and their bisector.
        let (n1, n2) = ((-ay * turn / la, ax * turn / la), (-by * turn / lb, bx * turn / lb));
        let (ux, uy) = (n1.0 + n2.0, n1.1 + n2.1);
        let lu = ux.hypot(uy);
        if lu < 1e-9 {
            continue;
        }
        let (ux, uy) = (ux / lu, uy / lu);
        let t = margin_at(c) / (ux * n1.0 + uy * n1.1);
        corners.push(Point::new((f64::from(c.x) + t * ux).round() as i32, (f64::from(c.y) + t * uy).round() as i32));
    }
    corners
}

/// Puts `corner` into the traced ring whose nearest side passes within `reach`
/// of it, between that side's ends, unless the ring already runs through it.
fn insert_corner(rings: &mut [Vec<Point>], corner: Point, reach: f64) {
    let mut best: Option<(f64, usize, usize)> = None;
    for (r, ring) in rings.iter().enumerate() {
        for k in 0..ring.len() {
            let d = point_segment_distance(corner, ring[k], ring[(k + 1) % ring.len()]);
            if best.is_none_or(|(b, _, _)| d < b) {
                best = Some((d, r, k));
            }
        }
    }
    if let Some((d, r, k)) = best
        && d >= 1.
        && d <= reach
    {
        rings[r].insert(k + 1, corner);
    }
}

/// Signed distance from `p` to a closed polygon: positive inside.
fn polygon_depth(polygon: &[Point], p: Point) -> f64 {
    let n = polygon.len();
    let d = (0..n)
        .map(|i| point_segment_distance(p, polygon[i], polygon[(i + 1) % n]))
        .fold(f64::INFINITY, f64::min);
    if polygon_contains(polygon, p) { d } else { -d }
}

/// A sampled scalar field over a rectangle of the board.
struct Grid {
    x0: i32,
    y0: i32,
    h: i32,
    nx: usize,
    ny: usize,
    v: Vec<f32>,
}
impl Grid {
    fn at(&self, i: usize, j: usize) -> Point {
        Point::new(self.x0 + i as i32 * self.h, self.y0 + j as i32 * self.h)
    }
    fn get(&self, i: usize, j: usize) -> f32 {
        self.v[j * self.nx + i]
    }
    /// The index of the sample nearest `p`, on the grid.
    fn index_near(&self, p: Point) -> usize {
        let i = ((f64::from(p.x - self.x0) / f64::from(self.h)).round().max(0.) as usize).min(self.nx - 1);
        let j = ((f64::from(p.y - self.y0) / f64::from(self.h)).round().max(0.) as usize).min(self.ny - 1);
        j * self.nx + i
    }
    /// The field at any point, bilinear between samples; `-inf` off the grid.
    fn sample(&self, p: Point) -> f32 {
        let fx = f64::from(p.x - self.x0) / f64::from(self.h);
        let fy = f64::from(p.y - self.y0) / f64::from(self.h);
        if fx < 0. || fy < 0. || fx >= (self.nx - 1) as f64 || fy >= (self.ny - 1) as f64 {
            return f32::NEG_INFINITY;
        }
        let (i, j) = (fx as usize, fy as usize);
        let (tx, ty) = ((fx - i as f64) as f32, (fy - j as f64) as f32);
        let top = self.get(i, j) * (1. - tx) + self.get(i + 1, j) * tx;
        let bottom = self.get(i, j + 1) * (1. - tx) + self.get(i + 1, j + 1) * tx;
        top * (1. - ty) + bottom * ty
    }
}

/// The new fill of each zone solved so far, by zone index (empty for the rest).
/// How many threads [`Board::try_fill_zones`] solves `layers` layers on: one
/// a layer, no more than the machine runs at once, and one in the web build,
/// which has no threads.
fn fill_workers(layers: usize) -> usize {
    if cfg!(target_arch = "wasm32") {
        return 1;
    }
    layers.min(std::thread::available_parallelism().map_or(1, std::num::NonZeroUsize::get)).max(1)
}

/// `solve` of each of `items`, on up to `workers` threads, each taking the
/// next item not yet taken; the answers in the order of `items`.
fn in_parallel<T: Sync, R: Send>(items: &[T], workers: usize, solve: impl Fn(&T) -> R + Sync) -> Vec<R> {
    if workers <= 1 || items.len() <= 1 {
        return items.iter().map(solve).collect();
    }
    let next = std::sync::atomic::AtomicUsize::new(0);
    let mut answers: Vec<Option<R>> = std::thread::scope(|scope| {
        let workers: Vec<_> = (0..workers)
            .map(|_| {
                scope.spawn(|| {
                    let mut done = vec![];
                    loop {
                        let k = next.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
                        let Some(item) = items.get(k) else { break done };
                        done.push((k, solve(item)));
                    }
                })
            })
            .collect();
        let mut answers: Vec<Option<R>> = (0..items.len()).map(|_| None).collect();
        for worker in workers {
            for (k, answer) in worker.join().unwrap_or_else(|panic| std::panic::resume_unwind(panic)) {
                answers[k] = Some(answer);
            }
        }
        answers
    });
    answers.iter_mut().map(|answer| answer.take().expect("every item is solved")).collect()
}


pub(super) fn solved_fills(solved: &[Option<(Vec<FillPiece>, ZoneReport)>]) -> Vec<&[FillPiece]> {
    solved.iter().map(|fill| fill.as_ref().map_or(&[][..], |(pieces, _)| pieces.as_slice())).collect()
}

/// A higher zone's fill as a zone under it measures it. A plane's fill can
/// have thousands of vertices where an outline had a few, so its edges are
/// bucketed by cell (a sample measures only the edges within `reach` of it)
/// and by row band (inside-or-out counts only the edges its row crosses).
struct FillIndex {
    edges: Vec<(Point, Point)>,
    near: Buckets,
    y0: i32,
    band: i32,
    bands: Vec<Vec<u32>>,
    lo: Point,
    hi: Point,
}
impl FillIndex {
    const BAND: i32 = 250;

    fn new(pieces: &[FillPiece], reach: i32) -> Self {
        let mut edges = vec![];
        for piece in pieces {
            for ring in piece.display_rings() {
                let ring = &ring[..];
                edges.extend((0..ring.len()).map(|i| (ring[i], ring[(i + 1) % ring.len()])));
            }
        }
        let (mut lo, mut hi) = (Point::new(i32::MAX, i32::MAX), Point::new(i32::MIN, i32::MIN));
        for &(a, _) in &edges {
            lo = Point::new(lo.x.min(a.x), lo.y.min(a.y));
            hi = Point::new(hi.x.max(a.x), hi.y.max(a.y));
        }
        let reach = reach.max(1);
        let mut near = Buckets::new(Point::new(lo.x - reach, lo.y - reach), Point::new(hi.x + reach, hi.y + reach), reach.max(Self::BAND));
        let bands_count = ((hi.y - lo.y) / Self::BAND + 1).max(1) as usize;
        let mut bands = vec![vec![]; bands_count];
        for (k, &(a, b)) in edges.iter().enumerate() {
            let (min, max) = (Point::new(a.x.min(b.x), a.y.min(b.y)), Point::new(a.x.max(b.x), a.y.max(b.y)));
            near.insert(k as u32, Point::new(min.x - reach, min.y - reach), Point::new(max.x + reach, max.y + reach));
            let first = ((min.y - lo.y) / Self::BAND) as usize;
            let last = (((max.y - lo.y) / Self::BAND) as usize).min(bands_count - 1);
            for band in &mut bands[first..=last] {
                band.push(k as u32);
            }
        }
        Self { edges, near, y0: lo.y, band: Self::BAND, bands, lo, hi }
    }

    /// Whether `p` is copper of the fill: inside an outer ring and in no hole
    /// (an even number of edges crossed to the right, as [`polygon_contains`]).
    fn inside(&self, p: Point) -> bool {
        if p.x < self.lo.x || p.x > self.hi.x || p.y < self.lo.y || p.y > self.hi.y {
            return false;
        }
        let band = (((p.y - self.y0) / self.band) as usize).min(self.bands.len() - 1);
        let (px, py) = (f64::from(p.x), f64::from(p.y));
        let mut inside = false;
        for &k in &self.bands[band] {
            let (a, b) = self.edges[k as usize];
            let (ax, ay, bx, by) = (f64::from(a.x), f64::from(a.y), f64::from(b.x), f64::from(b.y));
            if (ay > py) != (by > py) && px < ax + (py - ay) * (bx - ax) / (by - ay) {
                inside = !inside;
            }
        }
        inside
    }

    /// How far `p` is inside the fill's copper (negative outside), measured to
    /// `reach` at most: past that no answer changes the zone under it.
    fn depth(&self, p: Point, reach: f64) -> f64 {
        let d = self.near.near(p).iter()
            .map(|&k| { let (a, b) = self.edges[k as usize]; point_segment_distance(p, a, b) })
            .fold(reach, f64::min);
        if self.inside(p) { d } else { -d }
    }
}

/// Buckets of obstacles by square cell, so a sample asks only those near it.
struct Buckets {
    x0: i32,
    y0: i32,
    size: i32,
    nx: usize,
    ny: usize,
    cells: Vec<Vec<u32>>,
}
impl Buckets {
    fn new(min: Point, max: Point, size: i32) -> Self {
        let nx = ((max.x - min.x) / size + 1).max(1) as usize;
        let ny = ((max.y - min.y) / size + 1).max(1) as usize;
        Self { x0: min.x, y0: min.y, size, nx, ny, cells: vec![vec![]; nx * ny] }
    }
    fn cell(&self, x: i32, y: i32) -> (usize, usize) {
        let i = ((x - self.x0).div_euclid(self.size)).clamp(0, self.nx as i32 - 1) as usize;
        let j = ((y - self.y0).div_euclid(self.size)).clamp(0, self.ny as i32 - 1) as usize;
        (i, j)
    }
    fn insert(&mut self, index: u32, min: Point, max: Point) {
        let (i0, j0) = self.cell(min.x, min.y);
        let (i1, j1) = self.cell(max.x, max.y);
        for j in j0..=j1 {
            for i in i0..=i1 {
                self.cells[j * self.nx + i].push(index);
            }
        }
    }
    fn near(&self, p: Point) -> &[u32] {
        let (i, j) = self.cell(p.x, p.y);
        &self.cells[j * self.nx + i]
    }
}

/// The net each item's copper island carries, and which vias count as the zone's.
fn item_net<'a>(conn: &'a Connectivity, i: usize) -> Option<&'a str> {
    conn.island_net(conn.islands[i])
}

/// Fill zone `index` of `board`. `conn` is the board's connectivity WITHOUT any
/// zone's fill, so a stale fill never decides which net a track is on.
fn fill_zone(
    board: &Board,
    conn: &Connectivity,
    stitch: &Stitching,
    drills: &[super::drill_clearance::Drill<'_>],
    index: usize,
    above: &[&[FillPiece]],
) -> (Vec<FillPiece>, ZoneReport) {
    let (mut pieces, mut report, same_net) =
        trace_zone(board, conn, stitch, drills, index, RefillBoundary::Polygon(board), above);
    if report.empty_because.is_some() {
        return (pieces, report);
    }
    let before = pieces.len();
    remove_islands(&mut pieces, |piece| {
        let (pmin, pmax) = piece.bounds();
        same_net.iter().any(|&i| {
            let (lo, hi) = conn.items[i].shape.bounds();
            lo.x <= pmax.x && hi.x >= pmin.x && lo.y <= pmax.y && hi.y >= pmin.y
                && piece.touches(&conn.items[i].shape)
        })
    });
    // Largest first: the order a painter draws them in, and the one they are read in.
    pieces.sort_by(|a, b| b.area().total_cmp(&a.area()));
    finish_report(&mut report, before, pieces.len(), pieces.iter().map(FillPiece::area).sum::<f64>() + 0.);
    (pieces, report)
}

/// Drop each piece that `connected` says touches no copper of the zone's net,
/// but only once some piece does: a fill that touches none is kept whole, as
/// KiCad keeps it (measured with KiCad 9.0.9 and 10.0.9 on the original
/// zone-knockout fixtures).
fn remove_islands<P>(pieces: &mut Vec<P>, connected: impl Fn(&P) -> bool) {
    let joined: Vec<bool> = pieces.iter().map(connected).collect();
    if joined.contains(&true) {
        let mut flags = joined.into_iter();
        pieces.retain(|_| flags.next().unwrap());
    }
}

fn finish_report(report: &mut ZoneReport, before: usize, count: usize, area: f64) {
    report.islands_removed = before - count;
    report.pieces = count;
    report.area = area;
    if count == 0 {
        report.empty_because = Some("nothing is left of it once the clearances to other copper and to the board edge are kept".into());
    }
}

enum RefillBoundary<'a> {
    Polygon(&'a Board),
    Profile(&'a ProfileBoundary),
}

impl RefillBoundary<'_> {
    fn bounds(&self) -> (Point, Point) {
        match self {
            Self::Polygon(board) => board.outline_bounds(),
            Self::Profile(profile) => profile.grid_bounds(),
        }
    }

    fn edge_depth(&self, p: Point, clearance: f64, trace_slack: f64) -> f64 {
        match self {
            Self::Polygon(board) => polygon_depth(board.outline.polygon().expect("legacy polygon outline"), p) - clearance,
            Self::Profile(profile) => {
                // Trace slightly across the setback so the final analytic
                // intersection retains its circle, backed by the true field.
                profile.signed_distance(f64::from(p.x), f64::from(p.y)) - clearance + trace_slack
            }
        }
    }

    fn polygon_cutouts(&self) -> &[super::BoardCutout] {
        match self {
            Self::Polygon(board) => &board.cutouts,
            Self::Profile(_) => &[],
        }
    }
}


fn solve_profile_zone(
    board: &Board,
    conn: &Connectivity,
    stitch: &Stitching,
    drills: &[super::drill_clearance::Drill<'_>],
    boundary: &ProfileBoundary,
    index: usize,
    above: &[&[FillPiece]],
) -> Result<(Vec<ProfileFill>, ZoneReport), String> {
    let (traced, mut report, same_net) = trace_zone(board, conn, stitch, drills, index, RefillBoundary::Profile(boundary), above);
    if report.empty_because.is_some() {
        return Ok((vec![], report));
    }
    let mut clipped = boundary.clip_fill(&traced, board.rules.edge_clearance)
        .map_err(|error| format!("Could not refill {}: {error}", describe(&board.zones[index], board.layer_count)))?;
    let before = clipped.len();
    remove_islands(&mut clipped, |piece| same_net.iter().any(|&i| piece.touches(&conn.items[i].shape)));
    clipped.sort_by(|a, b| b.area().total_cmp(&a.area()));
    finish_report(&mut report, before, clipped.len(), clipped.iter().map(|piece| piece.area()).sum::<f64>() + 0.);
    Ok((clipped, report))
}

fn trace_zone(
    board: &Board,
    conn: &Connectivity,
    stitch: &Stitching,
    drills: &[super::drill_clearance::Drill<'_>],
    index: usize,
    boundary: RefillBoundary<'_>,
    above: &[&[FillPiece]],
) -> (Vec<FillPiece>, ZoneReport, Vec<usize>) {
    let zone = &board.zones[index];
    let mut report = ZoneReport {
        zone: zone.id,
        pieces: 0,
        area: 0.,
        islands_removed: 0,
        thermals: vec![],
        pitch: PITCH,
        empty_because: None,
        error: None,
        unstitched: vec![],
    };
    let rules = &board.rules;
    // Each piece of copper is kept clear by the larger of its net's class
    // clearance and the zone's ([`DesignRules::clearance_between`]); the zone's own
    // class clearance is the least any obstacle is kept clear by.
    // The zone's own clearance, when it has one, raises every one of them.
    let local = zone.clearance.unwrap_or(0).max(0);
    let own = rules.class_of(Some(zone.net.as_str())).clearance.max(0).max(local);
    let clearance_to = |nets: &BTreeSet<String>| {
        f64::from(rules.clearance_between_nets([zone.net.as_str()], nets.iter().map(String::as_str)).0.max(local))
    };
    // A custom clearance rule that holds of a piece of copper and this zone
    // keeps it clear by its own minimum instead, larger or smaller
    // ([`Board::custom_clearance`]); the sampling allows for the least.
    let this_zone = super::constraints::RuleSubject::Zone(zone.net.as_str());
    let least = rules.custom_clearance_range().map_or(own, |(least, _)| own.min(least.max(0)));
    let gap = f64::from(zone.thermal_gap.max(own));
    let half_width = f64::from(zone.min_width) / 2.;
    let layer = zone.layer;
    let on_layer = |item: &CopperItem| item.layers.0 <= layer && layer <= item.layers.1;

    // The rectangle to sample: the zone's bounds within the outline's.
    let (Some((zmin, zmax)), (omin, omax)) = (super::bounds_of(&zone.outline), boundary.bounds()) else {
        report.empty_because = Some("the zone has no outline".into());
        return (vec![], report, vec![]);
    };
    let min = Point::new(zmin.x.max(omin.x), zmin.y.max(omin.y));
    let max = Point::new(zmax.x.min(omax.x), zmax.y.min(omax.y));
    if min.x >= max.x || min.y >= max.y {
        report.empty_because = Some("the zone is outside the board".into());
        return (vec![], report, vec![]);
    }
    // A pitch fine enough that a clearance spans two samples, coarse enough that
    // the grid stays within MAX_SAMPLES.
    let mut h = PITCH.min((least / 2).max(10));
    let area = |h: i32| (((max.x - min.x) / h + 3) as usize) * (((max.y - min.y) / h + 3) as usize);
    while area(h) > MAX_SAMPLES {
        h *= 2;
    }
    report.pitch = h;
    // What interpolation, the simplification and rounding to whole micrometres can
    // cost at worst: the chord across a cell of a curve of radius the clearance
    // sags by (√2 h)² / 8r, and the rest is fixed. It is taken out of the fill only
    // where the traced fill is found nearer other copper than the rule (see the
    // tracing below); elsewhere the contour is taken [`TRACE_MARGIN`] in, about as
    // near the rule as KiCad 9 and 10 fill.
    let radius = f64::from(least.max(h));
    let margin = (2. * f64::from(h * h) / (8. * radius) + SIMPLIFY + 1. + 1.) as f32;

    // One ring of samples beyond the rectangle on every side, all outside, so every
    // contour closes.
    let x0 = min.x - h;
    let y0 = min.y - h;
    let nx = ((max.x - min.x) / h + 3) as usize;
    let ny = ((max.y - min.y) / h + 3) as usize;

    // The copper: what to keep clear of, what to relieve, what is solid.
    let ties = board.net_ties(conn);
    let mut obstacles: Vec<Obstacle> = vec![];
    let mut thermal_pads: Vec<(CopperRef, Shape)> = vec![];
    let mut same_net: Vec<usize> = vec![];
    for (i, item) in conn.items.iter().enumerate() {
        // A bare hole is kept clear of as a drill, below, and a net tie of
        // this net is filled over, as KiCad 10 fills it.
        if !on_layer(item) || board.is_bare_hole(item.owner) || ties.takes_net(item.owner, &zone.net) {
            continue;
        }
        let net = item_net(conn, i);
        // A netless via in the zone joins it only when its island was given the
        // zone's net for the whole board ([`stitching`]); one another net's zone
        // also holds is kept clear of, and said.
        let island = conn.islands[i];
        let held = matches!(item.owner, CopperRef::Via(_)) && holds(zone, item);
        let stitched = held && stitch.net.get(&island) == Some(&zone.net);
        if held && let Some(nets) = stitch.contested.get(&island) {
            let others = nets.iter().filter(|n| **n != zone.net).cloned().collect();
            report.unstitched.push((item.shape.center(), others));
        }
        if net == Some(zone.net.as_str()) || stitched {
            let pad = match item.owner {
                CopperRef::Pad { placement, pad } => Some(&board.placements[placement].footprint.pads[pad]),
                _ => None,
            };
            match pad.map(|pad| join(zone, pad)) {
                // A pad of the zone's net that joins no zone of it is kept
                // clear by the zone's own clearance, and joins nothing.
                Some(Join::Apart) => obstacles.push(Obstacle::Keep(item.shape.clone(), f64::from(own))),
                Some(Join::Relieved) => {
                    same_net.push(i);
                    thermal_pads.push((item.owner, item.shape.clone()));
                }
                Some(Join::Solid) | None => same_net.push(i),
            }
        } else {
            let custom = board.custom_clearance(&board.rule_subject(item.owner, net), &this_zone, (layer, layer));
            let clearance = custom.map_or_else(|| clearance_to(&conn.island_nets[island]), |c| f64::from(c.required));
            obstacles.push(Obstacle::Keep(item.shape.clone(), clearance));
        }
    }
    let hole_clearance = f64::from(rules.hole_to_copper_clearance.max(0));
    for drill in drills {
        if !on_layer(&drill.hole) || drill.net == Some(zone.net.as_str()) {
            continue;
        }
        let Shape::Capsule { radius: drill_radius, .. } = drill.hole.shape else {
            unreachable!("round drills and slots are capsules");
        };
        // An unplated slot is board edge too ([`Board::is_unplated_slot`]): the
        // pour keeps the edge clearance from it where that is the larger.
        let drill_clearance = if board.is_unplated_slot(drill.hole.owner) {
            hole_clearance.max(f64::from(rules.edge_clearance.max(0)))
        } else {
            hole_clearance
        };
        // The drill offset can curve more sharply than the copper contour.
        // For an offset smaller than a cell, use the cell size as the error bound.
        let offset_radius = f64::from(drill_radius) + drill_clearance;
        let extra_margin = if offset_radius < f64::from(h) {
            f64::from(h)
        } else {
            (f64::from(h * h) / 4. * (1. / offset_radius - 1. / radius)).max(0.)
        };
        obstacles.push(Obstacle::Drill(drill.hole.shape.clone(), drill_clearance + extra_margin));
    }
    let explicit_priorities = board.explicit_zone_priorities(layer);
    let mut fills: Vec<&[FillPiece]> = vec![];
    // The outlines of the other zones of this net on this layer, and which
    // obstacles are fills of this net: copper the minimum-width opening counts as
    // this zone's own (below).
    let mut kin: Vec<&[Point]> = vec![];
    let mut own_net_fills = vec![];
    for (other_index, earlier) in board.zones.iter().enumerate() {
        let meets = super::bounds_of(&earlier.outline).is_some_and(|(lo, hi)| lo.x <= zmax.x && lo.y <= zmax.y && hi.x >= zmin.x && hi.y >= zmin.y);
        if other_index != index && earlier.layer == layer && earlier.net == zone.net && meets {
            kin.push(&earlier.outline);
        }
        let precedes = if explicit_priorities {
            (earlier.priority.unwrap_or(0), earlier.id) > (zone.priority.unwrap_or(0), zone.id)
        } else {
            other_index < index
        };
        // A zone of another net that takes precedence keeps clear its FILL, as
        // KiCad does, not its whole outline: what it leaves inside its outline
        // (an island it removed, the clearance round a pad) is ground for this
        // one. It was solved first ([`Board::zone_fill_order`]).
        let fill = above.get(other_index).copied().unwrap_or_default();
        if precedes && earlier.layer == layer && earlier.net != zone.net && !fill.is_empty() {
            let custom = board.custom_clearance(&this_zone, &super::constraints::RuleSubject::Zone(earlier.net.as_str()), (layer, layer));
            let clearance = custom.map_or_else(
                || f64::from(rules.clearance_between(Some(zone.net.as_str()), Some(earlier.net.as_str())).0.max(local)),
                |c| f64::from(c.required),
            );
            obstacles.push(Obstacle::Fill(fills.len(), clearance));
            fills.push(fill);
        }
        // A zone of the same net with a higher priority keeps its fill to itself,
        // as KiCad 9 and 10 fill it: this one fills only round it (at equal
        // priorities both fill the whole of their outlines). The two overlap by a
        // micrometre or more, so their copper joins with no slit between.
        let higher = earlier.priority.unwrap_or(0) > zone.priority.unwrap_or(0);
        if higher && earlier.layer == layer && earlier.net == zone.net && !fill.is_empty() {
            own_net_fills.push(obstacles.len());
            obstacles.push(Obstacle::Fill(fills.len(), -f64::from(margin) - 1.));
            fills.push(fill);
        }
    }
    for area in &board.rule_areas {
        if area.restrictions.copperpour && area.layers.contains(&layer) {
            obstacles.push(Obstacle::Zone(area.outline.clone(), 0.));
        }
    }
    // A cutout is a hole in the board: the fill keeps the edge clearance from it
    // as it does from the outline.
    for cutout in boundary.polygon_cutouts() {
        let points = cutout.points.polygon().expect("legacy polygon cutout");
        obstacles.push(Obstacle::Zone(points.to_vec(), f64::from(rules.edge_clearance)));
    }
    let clearance = obstacles
        .iter()
        .map(|o| match o {
            Obstacle::Keep(_, c) | Obstacle::Drill(_, c) | Obstacle::Zone(_, c) | Obstacle::Fill(_, c) => *c,
        })
        .fold(f64::from(own), f64::max);
    // Far from every obstacle the field only needs to be known up to a cap: past
    // it, nothing the fill decides changes.
    let cap = (half_width + 4. * f64::from(h)) as f32;
    let reach = (clearance.max(gap) + f64::from(cap)) as i32 + h;
    let fills: Vec<FillIndex> = fills.iter().map(|pieces| FillIndex::new(pieces, reach)).collect();
    // Cells a quarter of a millimetre across. An obstacle filed away from a
    // sample's cell keeps more than `reach` from it, so what it would give
    // there is past `cap`, and the field takes the least of every obstacle
    // and `cap`: a cell of any size gives the same field, and a small one
    // reads fewer obstacles at each sample.
    let mut buckets = Buckets::new(Point::new(x0, y0), Point::new(x0 + nx as i32 * h, y0 + ny as i32 * h), 250);
    for (k, obstacle) in obstacles.iter().enumerate() {
        let (lo, hi) = match obstacle {
            Obstacle::Keep(shape, _) | Obstacle::Drill(shape, _) => shape.bounds(),
            Obstacle::Zone(outline, _) => super::bounds_of(outline).unwrap_or_default(),
            Obstacle::Fill(f, _) => (fills[*f].lo, fills[*f].hi),
        };
        buckets.insert(k as u32, Point::new(lo.x - reach, lo.y - reach), Point::new(hi.x + reach, hi.y + reach));
    }
    let mut relief = Buckets::new(Point::new(x0, y0), Point::new(x0 + nx as i32 * h, y0 + ny as i32 * h), 1000);
    for (k, (_, shape)) in thermal_pads.iter().enumerate() {
        let (lo, hi) = shape.bounds();
        relief.insert(k as u32, Point::new(lo.x - reach, lo.y - reach), Point::new(hi.x + reach, hi.y + reach));
    }

    // The base field: how far inside the fill region each sample is, before the
    // thermal gaps, and the thermal gaps.
    let edge_clearance = f64::from(rules.edge_clearance);
    let trace_slack = 2. * f64::from(h) + f64::from(margin);
    // `wide`: as the minimum-width opening sees it, where copper of this net in
    // another zone continues this one's: the outline is the union of theirs.
    // `own_net`: with a higher fill of this net as an obstacle (the fill keeps
    // to it; the opening and the check do not). KiCad 9 and 10 round a convex corner of the
    // outline by half the minimum width, and leave it square where a zone of the
    // same net covers it.
    let keep_in = |wide: bool, own_net: bool, p: Point| -> f32 {
        let mut outline = polygon_depth(&zone.outline, p);
        if wide && outline < f64::from(cap) {
            for other in &kin {
                outline = outline.max(polygon_depth(other, p));
            }
        }
        let mut v = outline.min(boundary.edge_depth(p, edge_clearance, trace_slack)) as f32;
        for &k in buckets.near(p) {
            if !own_net && own_net_fills.contains(&(k as usize)) {
                continue;
            }
            let d = match &obstacles[k as usize] {
                Obstacle::Keep(shape, c) => shape.distance_to_point(p) - c,
                Obstacle::Drill(shape, c) => -shape.depth(p) - c,
                Obstacle::Zone(outline, c) => -polygon_depth(outline, p) - c,
                Obstacle::Fill(f, c) => -fills[*f].depth(p, f64::from(reach)) - c,
            };
            v = v.min(d as f32);
        }
        v.min(cap)
    };
    let keep = |p: Point| keep_in(false, true, p);
    let mut base = Grid { x0, y0, h, nx, ny, v: vec![f32::NEG_INFINITY; nx * ny] };
    let mut clear = vec![f32::NEG_INFINITY; nx * ny];
    for j in 1..ny - 1 {
        for i in 1..nx - 1 {
            let p = base.at(i, j);
            let k = keep(p);
            let mut v = k;
            for &t in relief.near(p) {
                v = v.min((thermal_pads[t as usize].1.distance_to_point(p) - gap) as f32);
            }
            clear[j * nx + i] = k;
            base.v[j * nx + i] = v;
        }
    }
    // The field the opening finds its deep points on; the fill stays within the base field.
    let wide_v = if kin.is_empty() {
        None
    } else {
        let mut wide = base.v.clone();
        for j in 1..ny - 1 {
            for i in 1..nx - 1 {
                let p = base.at(i, j);
                let mut v = keep_in(true, false, p);
                for &t in relief.near(p) {
                    v = v.min((thermal_pads[t as usize].1.distance_to_point(p) - gap) as f32);
                }
                wide[j * nx + i] = v;
            }
        }
        Some(wide)
    };
    let open_v = wide_v.as_ref().unwrap_or(&base.v);

    // Open by the minimum width, on the field as it is: a
    // sample stays as far as some point at least half the width deep reaches, by
    // that point's own depth (a point `d` deep has a disc of radius `d - w/2` that
    // is all deep, and each point of it a disc of `w/2`). The deep points are the
    // deep samples and, between two samples, where the depth crosses half the width
    // and the peak of a ridge the two straddle, so a neck exactly the minimum width
    // is kept wherever the samples fall, and a pinch between round copper is kept
    // while the discs from its two sides still meet across it, as KiCad 9 and 10
    // keep both.
    let depth = |k: usize| f64::from(open_v[k]);
    let deep = |d: f64| d >= half_width - 0.5;
    let hf = f64::from(h);
    // For each sample, the deep point on the grid edge to its right and the one
    // above it, if any: (fraction of the edge, depth there).
    let mut between = vec![[None::<(f64, f64)>; 2]; nx * ny];
    for j in 1..ny - 1 {
        for i in 1..nx - 1 {
            let k = j * nx + i;
            for (side, step) in [1, nx].into_iter().enumerate() {
                let next = k + step;
                let (a, b) = (depth(k), depth(next));
                if !a.is_finite() || !b.is_finite() {
                    continue;
                }
                between[k][side] = if deep(a) != deep(b) {
                    Some(((half_width - a) / (b - a), half_width))
                } else if !deep(a) {
                    // Rising into the edge from both ends: the ridge is where the
                    // two slopes meet.
                    let (before, after) = (k.checked_sub(step), next + step);
                    match (before, (after < nx * ny).then_some(after)) {
                        (Some(before), Some(after)) => {
                            let (a0, b1) = (depth(before), depth(after));
                            let (up, down) = ((a - a0) / hf, (b - b1) / hf);
                            if a0.is_finite() && b1.is_finite() && up > 0. && down > 0. {
                                let x = ((b - a + down * hf) / (up + down)).clamp(0., hf);
                                let peak = a + up * x;
                                deep(peak).then_some((x / hf, peak))
                            } else {
                                None
                            }
                        }
                        _ => None,
                    }
                } else {
                    None
                };
            }
        }
    }
    let window = ((half_width + 2. * hf) / hf).ceil() as isize;
    let mut opened = base.v.clone();
    // The disc of the opening that keeps each sample: its centre and radius.
    let mut disc: Vec<Option<((f64, f64), f64)>> = vec![None; nx * ny];
    // Samples just short of every deep point, with the deep point that came
    // nearest on the grid.
    let mut short: Vec<(usize, (f64, f64), Option<(f64, f64)>)> = vec![];
    for j in 1..ny - 1 {
        for i in 1..nx - 1 {
            let v = base.v[j * nx + i];
            if v >= 0. && deep(depth(j * nx + i)) {
                let p = base.at(i, j);
                disc[j * nx + i] = Some(((f64::from(p.x), f64::from(p.y)), depth(j * nx + i)));
            }
            if v < 0. || deep(depth(j * nx + i)) {
                continue;
            }
            let mut best = f64::NEG_INFINITY;
            let mut from = (0., 0.);
            // The best deep point in each eighth of the turn round the sample.
            let mut octants = [(f64::NEG_INFINITY, (0., 0.)); 8];
            for dj in -window..=window {
                for di in -window..=window {
                    let (a, b) = (i as isize + di, j as isize + dj);
                    if a < 0 || b < 0 || a >= nx as isize || b >= ny as isize {
                        continue;
                    }
                    let q = b as usize * nx + a as usize;
                    let (x, y) = (di as f64, dj as f64);
                    let mut reach = |x: f64, y: f64, d: f64| {
                        let r = d - hf * (x * x + y * y).sqrt();
                        if r > best {
                            best = r;
                            from = (x, y);
                        }
                        let o = ((y.atan2(x) / std::f64::consts::FRAC_PI_4).floor() as isize).rem_euclid(8) as usize;
                        if r > octants[o].0 {
                            octants[o] = (r, (x, y));
                        }
                    };
                    if deep(depth(q)) {
                        reach(x, y, depth(q));
                    }
                    if let Some((t, d)) = between[q][0] {
                        reach(x + t, y, d);
                    }
                    if let Some((t, d)) = between[q][1] {
                        reach(x, y + t, d);
                    }
                }
            }
            // Slack of a micrometre so a wide region's own edge is not nibbled.
            opened[j * nx + i] = v.min((best + 1.) as f32);
            if best > -1. {
                let p = base.at(i, j);
                let r = hf * (from.0 * from.0 + from.1 * from.1).sqrt();
                disc[j * nx + i] = Some(((f64::from(p.x) + hf * from.0, f64::from(p.y) + hf * from.1), best + r));
            }
            if best < 0. && best >= -1.5 * hf {
                let p = base.at(i, j);
                let to = |(x, y): (f64, f64)| (f64::from(p.x) + hf * x, f64::from(p.y) + hf * y);
                // The best deep point on the far side from the nearest one.
                let across = octants
                    .iter()
                    .filter(|(r, (x, y))| r.is_finite() && x * from.0 + y * from.1 < 0.)
                    .max_by(|a, b| a.0.total_cmp(&b.0))
                    .map(|&(_, c)| to(c));
                short.push((j * nx + i, to(from), across));
            }
        }
    }

    // What the grid cannot resolve: a sample just short of every deep point is
    // measured again against the deep point nearest it, found on the field itself
    // to a micrometre; and where the nearest deep point on its far side is close
    // enough to that one that their discs meet across a gap narrower than the
    // minimum width, the gap is a pinch the fill keeps: the whole of it, within
    // half the width of the line between the two, as KiCad 9 and 10 keep it.
    let at_point = |p: (f64, f64)| -> f64 {
        let q = Point::new(p.0.round() as i32, p.1.round() as i32);
        let mut v = keep_in(wide_v.is_some(), wide_v.is_none(), q);
        for &t in relief.near(q) {
            v = v.min((thermal_pads[t as usize].1.distance_to_point(q) - gap) as f32);
        }
        f64::from(v)
    };
    let length = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
    // The deep point nearest `p`, from a deep `start`, by steps that halve.
    let nearest_deep = |p: (f64, f64), start: (f64, f64)| -> Option<(f64, f64)> {
        if !deep(at_point(start)) {
            return None;
        }
        let mut c = start;
        let mut step = hf;
        for _ in 0..400 {
            if step < 0.5 {
                break;
            }
            let moved = (0..8).map(|n| std::f64::consts::FRAC_PI_4 * f64::from(n)).find_map(|a| {
                let next = (c.0 + step * a.cos(), c.1 + step * a.sin());
                (length(next, p) < length(c, p) - 1e-9 && deep(at_point(next))).then_some(next)
            });
            match moved {
                Some(next) => c = next,
                None => step /= 2.,
            }
        }
        Some(c)
    };
    let mut bridges = vec![];
    for &(k, start, across) in &short {
        let p = base.at(k % nx, k / nx);
        let p = (f64::from(p.x), f64::from(p.y));
        let Some(a) = nearest_deep(p, start) else { continue };
        let reach = half_width - length(a, p);
        if reach >= 0. {
            opened[k] = base.v[k].min((reach + 1.) as f32);
            disc[k] = Some((a, half_width));
        }
        // A deep point on the far side whose disc meets this one's across a gap.
        if let Some(b) = across.and_then(|across| nearest_deep(p, across)) {
            let mid = ((a.0 + b.0) / 2., (a.1 + b.1) / 2.);
            if length(a, b) <= 2. * half_width + 1. && at_point(mid) < half_width - 1.5 {
                bridges.push((a, b));
            }
        }
    }
    for (a, b) in bridges {
        let (lo_x, hi_x) = (a.0.min(b.0) - half_width, a.0.max(b.0) + half_width);
        let (lo_y, hi_y) = (a.1.min(b.1) - half_width, a.1.max(b.1) + half_width);
        let i0 = (((lo_x - f64::from(x0)) / hf).floor().max(1.)) as usize;
        let i1 = (((hi_x - f64::from(x0)) / hf).ceil() as usize).min(nx - 2);
        let j0 = (((lo_y - f64::from(y0)) / hf).floor().max(1.)) as usize;
        let j1 = (((hi_y - f64::from(y0)) / hf).ceil() as usize).min(ny - 2);
        let (ux, uy) = (b.0 - a.0, b.1 - a.1);
        let span = ux * ux + uy * uy;
        for j in j0..=j1 {
            for i in i0..=i1 {
                let p = base.at(i, j);
                let (px, py) = (f64::from(p.x), f64::from(p.y));
                let t = (((px - a.0) * ux + (py - a.1) * uy) / span).clamp(0., 1.);
                if length((px, py), (a.0 + t * ux, a.1 + t * uy)) <= half_width {
                    let k = j * nx + i;
                    opened[k] = opened[k].max(base.v[k]);
                    disc[k] = None;
                }
            }
        }
    }
    // A pinch the opening cuts can leave its slit between two samples, each kept
    // by a disc from its own side: the trace would join them across it. Where two
    // neighbouring kept samples' discs do not meet and the line between them
    // leaves every disc of the opening near it, the weaker is taken out, so the
    // fill parts there as KiCad 9 and 10 part it.
    let cover = |m: (f64, f64)| -> f64 {
        let ci = ((m.0 - f64::from(x0)) / hf).round() as isize;
        let cj = ((m.1 - f64::from(y0)) / hf).round() as isize;
        let mut best = f64::NEG_INFINITY;
        for b in cj - window..=cj + window {
            for a in ci - window..=ci + window {
                if a < 0 || b < 0 || a >= nx as isize || b >= ny as isize {
                    continue;
                }
                let q = b as usize * nx + a as usize;
                let at = base.at(a as usize, b as usize);
                let (qx, qy) = (f64::from(at.x), f64::from(at.y));
                if deep(depth(q)) {
                    best = best.max(depth(q) - length(m, (qx, qy)));
                }
                if let Some((t, d)) = between[q][0] {
                    best = best.max(d - length(m, (qx + t * hf, qy)));
                }
                if let Some((t, d)) = between[q][1] {
                    best = best.max(d - length(m, (qx, qy + t * hf)));
                }
            }
        }
        best
    };
    let mut parted = vec![];
    for j in 1..ny - 1 {
        for i in 1..nx - 1 {
            let k = j * nx + i;
            let Some((ca, ra)) = disc[k] else { continue };
            for next in [k + 1, k + nx] {
                let Some((cb, rb)) = disc[next] else { continue };
                if opened[k] <= 0. || opened[next] <= 0. || length(ca, cb) <= ra + rb + 2. {
                    continue;
                }
                let (pa, pb) = (base.at(i, j), base.at(next % nx, next / nx));
                let (pa, pb) = ((f64::from(pa.x), f64::from(pa.y)), (f64::from(pb.x), f64::from(pb.y)));
                let slit = (1..8).any(|n| {
                    let t = f64::from(n) / 8.;
                    cover((pa.0 + t * (pb.0 - pa.0), pa.1 + t * (pb.1 - pa.1))) < -1.
                });
                if slit {
                    parted.push(if opened[k] < opened[next] { k } else { next });
                }
            }
        }
    }
    for k in parted {
        opened[k] = opened[k].min(-1.);
    }
    let mut field = Grid { v: opened, ..base };

    // Spokes: from each relieved pad out through the gap and a spoke's width into
    // the fill, laid only where the fill is there to meet. As KiCad 9 and 10 lay
    // them by default, a round pad's four spokes run on the diagonals and any
    // other pad's along ±x and ±y; a spoke starts at the pad's drilled edge, so
    // the hole is left open.
    let diagonal = std::f64::consts::FRAC_1_SQRT_2;
    for (owner, shape) in &thermal_pads {
        let (lo, hi) = shape.bounds();
        let centre = shape.center();
        let half = [(hi.x - lo.x) / 2, (hi.y - lo.y) / 2];
        let round = matches!(shape, Shape::Capsule { a, b, .. } if a == b);
        let hole = drills.iter().find(|drill| drill.hole.owner == *owner).map(|drill| &drill.hole.shape);
        // A zone that relieves every pad narrows each spoke to the pad's smaller
        // side, as KiCad 9 and 10 fill it, so a small pad's spokes stay within
        // it; a zone that relieves only through-hole pads keeps its width.
        // A pad that asks for reliefs itself is narrowed so too (KiCad 9 and 10).
        let own_relief = match owner {
            CopperRef::Pad { placement, pad } => board.placements[*placement].footprint.pads[*pad].zone_connection.is_some(),
            _ => false,
        };
        let width = match zone.pad_connection {
            _ if own_relief => zone.spoke_width.min(2 * half[0].min(half[1])).max(1),
            PadConnection::Every => zone.spoke_width.min(2 * half[0].min(half[1])).max(1),
            PadConnection::ThroughHole | PadConnection::Solid => zone.spoke_width,
        };
        let spoke_half = f64::from(width) / 2.;
        let mut spokes = 0u8;
        let directions = match round {
            true => [(diagonal, diagonal), (-diagonal, diagonal), (-diagonal, -diagonal), (diagonal, -diagonal)],
            false => [(1., 0.), (-1., 0.), (0., 1.), (0., -1.)],
        };
        for (dx, dy) in directions {
            let extent = f64::from(match (round, dx != 0.) {
                (true, _) => half[0],
                (false, true) => half[0],
                (false, false) => half[1],
            });
            let meet = extent + gap + spoke_half.max(f64::from(h));
            let probe = Point::new(centre.x + (dx * meet).round() as i32, centre.y + (dy * meet).round() as i32);
            if field.sample(probe) <= 0. {
                continue;
            }
            let length = extent + gap + 2. * spoke_half;
            let end = Point::new(centre.x + (dx * length).round() as i32, centre.y + (dy * length).round() as i32);
            let spoke = Shape::segment(centre, end, width);
            let (s0, s1) = spoke.bounds();
            let i0 = ((s0.x - x0) / h - 1).max(1) as usize;
            let j0 = ((s0.y - y0) / h - 1).max(1) as usize;
            let i1 = (((s1.x - x0) / h + 2) as usize).min(nx - 2);
            let j1 = (((s1.y - y0) / h + 2) as usize).min(ny - 2);
            for j in j0..=j1 {
                for i in i0..=i1 {
                    let p = field.at(i, j);
                    let mut s = spoke_half - point_segment_distance(p, centre, end);
                    if let Some(hole) = hole {
                        s = s.min(-hole.depth(p));
                    }
                    let s = s as f32;
                    let v = s.min(clear[j * nx + i]);
                    let cell = &mut field.v[j * nx + i];
                    *cell = cell.max(v);
                }
            }
            spokes += 1;
        }
        report.thermals.push(Thermal { owner: *owner, at: centre, spokes });
    }

    // Trace, check, sort into pieces, drop the islands. The contour is taken
    // [`TRACE_MARGIN`] in, and every segment of what is traced is checked at its
    // ends and every [`CHECK_STEP`] along it: where it is nearer other copper,
    // the edge or the outline than the rule, the samples round it pay what it
    // lacks (and a little more), up to the whole margin, and the fill is traced
    // again; round a point still short after [`PAY_PASSES`] such passes the
    // samples pay the whole margin, reaching one sample further out each pass for
    // [`LOCAL_PASSES`] passes, since the step where paid meets unpaid can leave a
    // point a fraction of a micrometre short next to it. Paying the whole margin at every short point puts much
    // of the edge of a crowded pour, which is mostly round copper and drills, the
    // whole margin in, a band about ten micrometres wide that KiCad fills. Round a relieved pad,
    // whose gap and spokes meet in corners no margin covers and which is the pad's
    // own net, the samples pay the whole margin from the start, as they always
    // have. If that still does not settle it, the whole zone pays the margin, as
    // it did before the check.
    // The rule each traced point is checked against: copper of other nets, the
    // edge, the outline and keepouts. A higher fill of this net is not a rule, so
    // where the grid cuts one of its square corners and the fill runs a little
    // further into copper of its own net, that is no shortfall.
    let exact = |p: Point| f64::from(keep_in(false, false, p));
    let full = vec![margin; nx * ny];
    let mut paid = vec![TRACE_MARGIN; nx * ny];
    for (_, shape) in &thermal_pads {
        let (lo, hi) = shape.bounds();
        let around = gap as i32 + 2 * h;
        let i0 = ((lo.x - around - x0) / h).max(0) as usize;
        let j0 = ((lo.y - around - y0) / h).max(0) as usize;
        let i1 = (((hi.x + around - x0) / h + 1).max(0) as usize).min(nx - 1);
        let j1 = (((hi.y + around - y0) / h + 1).max(0) as usize).min(ny - 1);
        for j in j0..=j1 {
            for i in i0..=i1 {
                paid[j * nx + i] = margin;
            }
        }
    }
    let mut rings: Vec<Vec<Point>>;
    let mut pass = 0;
    // What the check found at each point it measured: a pass retraces the
    // whole fill, but away from where the last one paid the rings come out
    // the same, through the same points, and the rule there has not moved.
    let mut measured: std::collections::HashMap<(i32, i32), f64> = std::collections::HashMap::new();
    loop {
        let traced = Grid { v: field.v.iter().zip(&paid).map(|(v, m)| v - m).collect(), ..field };
        rings = contour(&traced)
            .into_iter()
            .map(|ring| simplify_ring(&ring, SIMPLIFY))
            .filter(|ring| ring.len() >= 3)
            .map(|ring| super::simplify_path(ring.iter().map(|&(x, y)| Point::new(x.round() as i32, y.round() as i32)).collect()))
            .collect();
        // The grid cuts a square corner across its cell: put back each convex
        // corner of the outline that the opening keeps square (copper of this net
        // continues past it), at the traced margin inside both of its sides. The
        // check below measures it with the rest.
        if wide_v.is_some() {
            for corner in square_corners(&zone.outline, |c| f64::from(paid[field.index_near(c)])) {
                if exact(corner) < CHECK_SLACK || f64::from(keep_in(true, false, corner)) < half_width {
                    continue;
                }
                insert_corner(&mut rings, corner, 2. * f64::from(h));
            }
        }
        if paid == full {
            break;
        }
        let mut near = vec![];
        for ring in &rings {
            for (k, &a) in ring.iter().enumerate() {
                let b = ring[(k + 1) % ring.len()];
                let (dx, dy) = (f64::from(b.x - a.x), f64::from(b.y - a.y));
                let steps = (dx.hypot(dy) / CHECK_STEP).ceil().max(1.) as i32;
                let along = (0..steps).map(|n| {
                    let t = f64::from(n) / f64::from(steps);
                    Point::new(a.x + (t * dx).round() as i32, a.y + (t * dy).round() as i32)
                });
                near.extend(along.filter_map(|p| {
                    let e = *measured.entry((p.x, p.y)).or_insert_with(|| exact(p));
                    (e < CHECK_SLACK).then_some((p, CHECK_SLACK - e))
                }));
            }
        }
        if near.is_empty() {
            break;
        }
        pass += 1;
        if pass == PAY_PASSES + LOCAL_PASSES + 1 {
            paid.clone_from(&full);
            continue;
        }
        for (p, short) in near {
            let (i, j) = ((p.x - x0) / h, (p.y - y0) / h);
            let reach = if pass <= PAY_PASSES { 0 } else { (pass - PAY_PASSES) as i32 };
            let cells = || ((j - reach).max(0)..=(j + 1 + reach).min(ny as i32 - 1)).flat_map(move |jj| ((i - reach).max(0)..=(i + 1 + reach).min(nx as i32 - 1)).map(move |ii| jj as usize * nx + ii as usize));
            // What the samples round it pay now, and that plus what the point lacks.
            let now = cells().map(|k| paid[k]).fold(0., f32::max);
            let more = if pass <= PAY_PASSES { now + short as f32 + PAY_SLACK } else { margin };
            for k in cells() {
                paid[k] = paid[k].max(more.min(full[k]));
            }
        }
    }
    let mut outers: Vec<Vec<Point>> = vec![];
    let mut holes: Vec<Vec<Point>> = vec![];
    for ring in rings {
        let area = ring_area(&ring);
        if area > 0. {
            outers.push(ring);
        } else if area < 0. {
            holes.push(ring);
        }
    }
    let mut pieces: Vec<FillPiece> = outers
        .into_iter()
        .map(|outer| FillPiece::polygon(outer, vec![]))
        .collect();
    // Each hole goes to the smallest outer ring that holds it.
    for hole in holes {
        let probe = hole[0];
        let owner = pieces
            .iter()
            .enumerate()
            .filter(|(_, p)| polygon_contains(&p.outer, probe))
            .min_by(|a, b| ring_area(&a.1.outer).total_cmp(&ring_area(&b.1.outer)))
            .map(|(k, _)| k);
        if let Some(k) = owner {
            pieces[k].holes.push(hole);
        }
    }
    (pieces, report, same_net)
}

/// The zero contour of a field, as closed rings in board micrometres, the fill
/// (the positive side) on the left of each: outer rings turn positively, holes
/// negatively. Marching squares, with each crossing interpolated along its grid
/// edge and a saddle resolved by the cell's mean.
fn contour(grid: &Grid) -> Vec<Vec<(f64, f64)>> {
    let (nx, ny) = (grid.nx, grid.ny);
    let value = |i: usize, j: usize| {
        let v = grid.get(i, j);
        if v == 0. { -1e-6 } else { v }
    };
    // Edge ids: 2·(j·nx + i) is the edge from sample (i, j) to (i+1, j); one more is
    // the edge from (i, j) to (i, j+1).
    let horizontal = |i: usize, j: usize| 2 * (j * nx + i);
    let vertical = |i: usize, j: usize| 2 * (j * nx + i) + 1;
    let point = |edge: usize| -> (f64, f64) {
        let cell = edge / 2;
        let (i, j) = (cell % nx, cell / nx);
        let (i2, j2) = if edge % 2 == 0 { (i + 1, j) } else { (i, j + 1) };
        let (va, vb) = (f64::from(value(i, j)), f64::from(value(i2, j2)));
        let t = va / (va - vb);
        let (a, b) = (grid.at(i, j), grid.at(i2, j2));
        (
            f64::from(a.x) + t * f64::from(b.x - a.x),
            f64::from(a.y) + t * f64::from(b.y - a.y),
        )
    };
    let mut next: HashMap<usize, usize> = HashMap::new();
    for j in 0..ny - 1 {
        for i in 0..nx - 1 {
            let c = [value(i, j), value(i + 1, j), value(i + 1, j + 1), value(i, j + 1)];
            let inside = c.map(|v| v > 0.);
            let case = inside.iter().enumerate().fold(0, |acc, (k, &b)| acc | (usize::from(b) << k));
            if case == 0 || case == 15 {
                continue;
            }
            let edges = [horizontal(i, j), vertical(i + 1, j), horizontal(i, j + 1), vertical(i, j)];
            // Edge k runs from corner k to corner k+1: an exit where the fill ends
            // along it, an entry where it starts.
            let exits: Vec<usize> = (0..4).filter(|&k| inside[k] && !inside[(k + 1) % 4]).collect();
            if exits.len() == 1 {
                let entry = (0..4).find(|&k| !inside[k] && inside[(k + 1) % 4]).unwrap();
                next.insert(edges[exits[0]], edges[entry]);
            } else {
                let joined = c.iter().map(|&v| f64::from(v)).sum::<f64>() > 0.;
                for &k in &exits {
                    let entry = if joined { (k + 1) % 4 } else { (k + 3) % 4 };
                    next.insert(edges[k], edges[entry]);
                }
            }
        }
    }
    let mut starts: Vec<usize> = next.keys().copied().collect();
    starts.sort_unstable();
    let mut seen = std::collections::HashSet::new();
    let mut rings = vec![];
    for start in starts {
        if seen.contains(&start) {
            continue;
        }
        let mut ring = vec![];
        let mut edge = start;
        loop {
            if !seen.insert(edge) {
                break;
            }
            ring.push(point(edge));
            match next.get(&edge) {
                Some(&n) => edge = n,
                None => break,
            }
        }
        if ring.len() >= 3 {
            rings.push(ring);
        }
    }
    rings
}

/// A closed ring simplified to within `tolerance`: Douglas–Peucker on the two
/// halves between the first point and the point farthest from it.
fn simplify_ring(ring: &[(f64, f64)], tolerance: f64) -> Vec<(f64, f64)> {
    if ring.len() < 4 {
        return ring.to_vec();
    }
    let d2 = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).powi(2) + (a.1 - b.1).powi(2);
    let far = (1..ring.len())
        .max_by(|&a, &b| d2(ring[0], ring[a]).total_cmp(&d2(ring[0], ring[b])))
        .unwrap();
    let mut keep = vec![false; ring.len()];
    keep[0] = true;
    keep[far] = true;
    let closed: Vec<(f64, f64)> = ring.iter().copied().chain(std::iter::once(ring[0])).collect();
    let mut stack = vec![(0, far), (far, ring.len())];
    while let Some((a, b)) = stack.pop() {
        if b <= a + 1 {
            continue;
        }
        let (pa, pb) = (closed[a], closed[b]);
        let (dx, dy) = (pb.0 - pa.0, pb.1 - pa.1);
        let len = dx.hypot(dy);
        let mut worst = (0., a);
        for (k, &p) in closed.iter().enumerate().take(b).skip(a + 1) {
            let d = if len < 1e-9 {
                (p.0 - pa.0).hypot(p.1 - pa.1)
            } else {
                ((p.0 - pa.0) * dy - (p.1 - pa.1) * dx).abs() / len
            };
            if d > worst.0 {
                worst = (d, k);
            }
        }
        if worst.0 > tolerance {
            keep[worst.1] = true;
            stack.push((a, worst.1));
            stack.push((worst.1, b));
        }
    }
    ring.iter().zip(keep).filter(|(_, k)| *k).map(|(p, _)| *p).collect()
}

/// Trapezoids covering a set of rings by the even-odd rule, as triangles: each
/// strip between two consecutive vertex heights is cut where the rings' edges
/// cross it and filled between alternate crossings, and a span runs on down
/// through the strips while the same two edges bound it, so a trapezoid ends
/// only where its pair of edges changes, not at every vertex height of the
/// piece. Robust for any rings that do not cross one another, holes included,
/// which is what a fill is — and what neither a fan nor ear clipping without
/// hole bridging can draw.
///
/// The triangles are WATERTIGHT: where a trapezoid meets those above or below
/// it, each side's edge is split at every point the other side has on that
/// line, and every point is computed once, so two neighbouring triangles share
/// their corners exactly and no edge inside the fill is used by one triangle
/// alone (the 3D view outlines a hovered face by exactly those edges). A
/// trapezoid with points on its top or bottom edge is fanned from its centre.
pub fn fill_triangles(rings: &[&[Point]]) -> Vec<[(f64, f64); 3]> {
    type Edge = ((f64, f64), (f64, f64));
    let mut edges: Vec<Edge> = vec![];
    let mut ys: Vec<i32> = vec![];
    for ring in rings {
        for i in 0..ring.len() {
            let (a, b) = (ring[i], ring[(i + 1) % ring.len()]);
            ys.push(a.y);
            if a.y != b.y {
                let (a, b) = if a.y < b.y { (a, b) } else { (b, a) };
                edges.push(((f64::from(a.x), f64::from(a.y)), (f64::from(b.x), f64::from(b.y))));
            }
        }
    }
    ys.sort_unstable();
    ys.dedup();
    edges.sort_by(|a, b| a.0.1.total_cmp(&b.0.1));
    // An edge's x at `y`, EXACT at both of its ends, so the edge that ends at a
    // vertex and the one that starts there agree on it to the bit.
    let x_at = |e: &Edge, y: f64| {
        if y == e.0.1 {
            e.0.0
        } else if y == e.1.1 {
            e.1.0
        } else {
            e.0.0 + (e.1.0 - e.0.0) * (y - e.0.1) / (e.1.1 - e.0.1)
        }
    };
    // The filled spans, each run down while the same two edges bound it:
    // (left edge, right edge, line of its top, line of its bottom). A span is
    // cut only where the pair bounding it changes, not at every vertex height.
    let mut spans: Vec<(usize, usize, usize, usize)> = vec![];
    let mut open: BTreeMap<(usize, usize), usize> = BTreeMap::new();
    let mut active: Vec<usize> = vec![];
    let mut next_edge = 0;
    for (k, w) in ys.windows(2).enumerate() {
        let (top, bottom) = (f64::from(w[0]), f64::from(w[1]));
        while next_edge < edges.len() && edges[next_edge].0.1 <= top {
            active.push(next_edge);
            next_edge += 1;
        }
        active.retain(|&e| edges[e].1.1 > top);
        let mid = (top + bottom) / 2.;
        let mut crossing: Vec<(f64, usize)> = active
            .iter()
            .filter(|&&e| edges[e].0.1 <= top && edges[e].1.1 >= bottom)
            .map(|&e| (x_at(&edges[e], mid), e))
            .collect();
        crossing.sort_by(|a, b| a.0.total_cmp(&b.0).then(a.1.cmp(&b.1)));
        let mut still = BTreeMap::new();
        for pair in crossing.chunks_exact(2) {
            let key = (pair[0].1, pair[1].1);
            still.insert(key, open.remove(&key).unwrap_or(k));
        }
        for ((l, r), from) in std::mem::replace(&mut open, still) {
            spans.push((l, r, from, k));
        }
    }
    for ((l, r), from) in open {
        spans.push((l, r, from, ys.len() - 1));
    }
    // Every corner on each horizontal line, from the spans on both sides of it.
    let corners = |&(l, r, from, to): &(usize, usize, usize, usize)| {
        let (top, bottom) = (f64::from(ys[from]), f64::from(ys[to]));
        [x_at(&edges[l], top), x_at(&edges[r], top), x_at(&edges[l], bottom), x_at(&edges[r], bottom)]
    };
    let mut lines: Vec<Vec<f64>> = vec![vec![]; ys.len()];
    for span in &spans {
        let [lt, rt, lb, rb] = corners(span);
        lines[span.2].extend([lt, rt]);
        lines[span.3].extend([lb, rb]);
    }
    for line in &mut lines {
        line.sort_by(f64::total_cmp);
        line.dedup();
    }
    let mut out = vec![];
    for span in &spans {
        let (k, end) = (span.2, span.3);
        let (top, bottom) = (f64::from(ys[k]), f64::from(ys[end]));
        let [lt, rt, lb, rb] = corners(span);
        {
            let mut polygon: Vec<(f64, f64)> = vec![(lt, top)];
            polygon.extend(lines[k].iter().filter(|&&x| x > lt && x < rt).map(|&x| (x, top)));
            polygon.push((rt, top));
            polygon.push((rb, bottom));
            polygon.extend(lines[end].iter().rev().filter(|&&x| x > lb && x < rb).map(|&x| (x, bottom)));
            polygon.push((lb, bottom));
            polygon.dedup();
            if polygon.len() > 1 && polygon.first() == polygon.last() {
                polygon.pop();
            }
            let area2 = |a: (f64, f64), b: (f64, f64), c: (f64, f64)| {
                ((b.0 - a.0) * (c.1 - a.1) - (b.1 - a.1) * (c.0 - a.0)).abs()
            };
            if polygon.len() == 3 {
                if area2(polygon[0], polygon[1], polygon[2]) > 0. {
                    out.push([polygon[0], polygon[1], polygon[2]]);
                }
            } else if polygon.len() == 4 {
                for tri in [[polygon[0], polygon[1], polygon[2]], [polygon[0], polygon[2], polygon[3]]] {
                    if area2(tri[0], tri[1], tri[2]) > 0. {
                        out.push(tri);
                    }
                }
            } else if polygon.len() > 4 {
                let n = polygon.len() as f64;
                let centre = (
                    polygon.iter().map(|p| p.0).sum::<f64>() / n,
                    polygon.iter().map(|p| p.1).sum::<f64>() / n,
                );
                for i in 0..polygon.len() {
                    let tri = [centre, polygon[i], polygon[(i + 1) % polygon.len()]];
                    if area2(tri[0], tri[1], tri[2]) > 0. {
                        out.push(tri);
                    }
                }
            }
        }
    }
    out
}

/// A piece's rings as ONE ring, each hole joined to the outside by a cut-in: a
/// zero-width slit from the hole's leftmost vertex straight left to the nearest
/// edge, walked in and back out. The way a Gerber region carries a hole without a
/// clear-polarity step (which would also clear any copper drawn before it).
/// The outer ring comes out turning positively and each hole negatively.
pub fn fractured(piece: &FillPiece) -> Vec<Point> {
    let mut outer = piece.outer.clone();
    if ring_area(&outer) < 0. {
        outer.reverse();
    }
    let mut holes: Vec<Vec<Point>> = piece
        .holes
        .iter()
        .map(|h| {
            let mut h = h.clone();
            if ring_area(&h) > 0. {
                h.reverse();
            }
            // Start each hole at its leftmost vertex.
            let k = (0..h.len()).min_by_key(|&k| (h[k].x, h[k].y)).unwrap_or(0);
            h.rotate_left(k);
            h
        })
        .collect();
    holes.sort_by_key(|h| (h[0].x, h[0].y));
    for hole in holes {
        let v = hole[0];
        // The nearest edge of the ring so far that the ray from `v` leftwards meets.
        let mut best: Option<(f64, usize, Point)> = None;
        let n = outer.len();
        for i in 0..n {
            let (a, b) = (outer[i], outer[(i + 1) % n]);
            // Half-open, so a ring vertex level with `v` is met once.
            if (a.y <= v.y) == (b.y <= v.y) {
                continue;
            }
            let t = f64::from(v.y - a.y) / f64::from(b.y - a.y);
            let x = f64::from(a.x) + t * f64::from(b.x - a.x);
            if x > f64::from(v.x) {
                continue;
            }
            let d = f64::from(v.x) - x;
            if best.is_none_or(|(bd, ..)| d < bd) {
                best = Some((d, i, Point::new(x.round() as i32, v.y)));
            }
        }
        let Some((_, i, at)) = best else { continue };
        let mut spliced = Vec::with_capacity(n + hole.len() + 3);
        spliced.extend_from_slice(&outer[..=i]);
        if outer[i] != at {
            spliced.push(at);
        }
        spliced.extend(hole.iter().copied());
        spliced.push(v);
        spliced.push(at);
        spliced.extend_from_slice(&outer[i + 1..]);
        outer = spliced;
    }
    outer
}

/// A zone's settings as a line: "GND on B.Cu".
pub fn describe(zone: &Zone, layer_count: u8) -> String {
    format!("{} zone on {}", zone.net, super::layer_name(zone.layer, layer_count))
}

