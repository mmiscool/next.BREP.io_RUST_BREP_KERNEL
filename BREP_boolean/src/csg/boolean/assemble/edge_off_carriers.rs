//! `BREP_ASSEMBLY_EDGE_OFF_CARRIERS_REFUSED` (default off): a body with an edge farther off one of
//! its two faces than the inputs allow is refused, not returned.
//!
//! The edge pass ([`super::edges`]) measures every edge it reads against its two carriers and
//! rebuilds the ones it can. One it cannot ("both carriers curved, no planar trim to take") stays
//! where it was, and validation compares edges with vertices and pcurves, not with the other
//! face's surface. A pin 1e-3 off its bore, ends flush, came back from `bush ^ pin` as its two
//! walls alone, closed against each other along rims standing 1e-3 (about 700 `r`) off one wall,
//! at two thirds of its volume.
//!
//! Placement rule (the tolerance rule's 12-23 addendum): an entity is in place within `e* + r`
//! of its carriers, `e*` the inputs' own inexactness there, and may be let be only while
//! `e* <= 10 r`. This first form needs no search: an edge more than `11 r` off fails either way,
//! and `e*` is bounded from above by how far any operand's own edge stands off its own faces. So
//! the bar is `max(11 r, input + r)` ([`Bar`]), held above the assembler's weld floor, and only
//! edges of faces the operation touched are read.
//!
//! An edge counts as off a face only when two readings agree (`stand_off`). The projection onto
//! the surface alone read edges of swept drums and of cones tangent along a ruling as 40 to
//! 4,000 `r` off where the face's own trim lies on them to 1e-8.
use crate::topology::{EdgeRecord, FaceRecord};
use crate::{BrepSolid, KernelRefusal, KernelStage};
use rustc_hash::{FxHashMap, FxHashSet as HashSet};

pub(super) fn enabled() -> bool {
    crate::switch!("BREP_ASSEMBLY_EDGE_OFF_CARRIERS_REFUSED", false)
}

/// Stations read along an edge and along a trim.
const STATIONS: u32 = 16;

/// How far `edge` stands off `face`, read two ways that must both say so: the edge's stations
/// against the surface, and the face's own trim of it (the surface along the coedge's pcurve)
/// against the edge. The first alone reads a point past a patch's border or beside its seam as
/// off; the second takes no projection onto the surface. `None` where either cannot be read.
pub(crate) fn stand_off(edge: &EdgeRecord, face: &FaceRecord) -> Option<f64> {
    let coedge = face.loops.iter().flat_map(|ring| &ring.coedges).find(|coedge| coedge.edge_id == edge.id)?;
    let mut surface = 0.0f64;
    for k in 0..=STATIONS {
        let point = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * f64::from(k) / f64::from(STATIONS)).ok()?;
        surface = surface.max(crate::project_point_to_surface(&face.surface, point).ok()?.distance);
    }
    let [s0, s1] = coedge.pcurve.domain().ok()?;
    let mut trim = 0.0f64;
    for k in 0..=STATIONS {
        let uv = coedge.pcurve.evaluate(s0 + (s1 - s0) * f64::from(k) / f64::from(STATIONS)).ok()?;
        let on = face.surface.evaluate_extended(uv.x, uv.y).ok()?;
        trim = trim.max(crate::project_point_to_curve(&edge.curve, on).ok()?.distance);
    }
    Some(surface.min(trim))
}

/// What the two-use edges of `solid` (of a face in `scope`, when given) stand off their faces: the
/// worst with its id, 0 where none qualifies, and how many could not be read.
struct Reading {
    worst: Option<(u64, f64)>,
    unread: usize,
}

impl Reading {
    fn of(solid: &BrepSolid, scope: Option<&HashSet<u64>>) -> Self {
        let faces: Vec<_> = solid.shells.iter().flat_map(|shell| &shell.faces).collect();
        let mut uses = FxHashMap::<u64, Vec<usize>>::default();
        for (index, face) in faces.iter().enumerate() {
            for coedge in face.loops.iter().flat_map(|ring| &ring.coedges) {
                uses.entry(coedge.edge_id).or_default().push(index);
            }
        }
        let mut reading = Self { worst: None, unread: 0 };
        for edge in &solid.edges {
            let Some(at) = uses.get(&edge.id) else { continue };
            if edge.degenerate || !(edge.t1 > edge.t0) || at.len() != 2 || at[0] == at[1] {
                continue;
            }
            if scope.is_some_and(|scope| at.iter().all(|&index| !scope.contains(&faces[index].id))) {
                continue;
            }
            let Some(off) = stand_off(edge, faces[at[0]]).zip(stand_off(edge, faces[at[1]])).map(|(one, other)| one.max(other)) else {
                reading.unread += 1;
                continue;
            };
            if reading.worst.is_none_or(|(_, most)| off > most) {
                reading.worst = Some((edge.id, off));
            }
        }
        reading
    }

    fn off(&self) -> f64 {
        self.worst.map_or(0.0, |(_, off)| off)
    }
}

/// The bar an edge of the result may stand off a face it bounds, in two parts: what the placement
/// rule allows for these `operands` (`11 r`, or their own worst edge and `r` more), and the
/// assembler's weld floor, under which a rim it welded stands off the face whose rim it was.
/// Until the floor follows the resolution the guard refuses only above both.
pub(crate) struct Bar {
    pub(crate) r: f64,
    /// The worst any operand's own edge stands off a face it bounds.
    pub(crate) own: f64,
    pub(crate) placement: f64,
}

impl Bar {
    pub(crate) fn of(operands: &[&BrepSolid]) -> Option<Self> {
        let r = brep_topology::Resolution::of(operands)?.r;
        let own = operands.iter().map(|operand| Reading::of(operand, None).off()).fold(0.0f64, f64::max);
        Some(Self { r, own, placement: (11.0 * r).max(own + r) })
    }

    pub(super) fn with_weld_floor(&self) -> f64 {
        self.placement.max(crate::tolerance::WELD_FLOOR)
    }
}

/// What the guard reads of `solid` against the bodies it was made from, for a caller outside the
/// assembler that decides for itself (a step that drops or collapses something holds its result
/// to `own + r`, not to the placement allowance or the weld floor, which are the assembler's).
#[derive(Clone, Copy, Debug)]
pub struct EdgesOffFaces {
    /// The edge standing farthest off a face it bounds, and how far; `None` if none was read.
    pub worst: Option<(u64, f64)>,
    /// The resolution of the `operands`.
    pub r: f64,
    /// The worst any operand's own edge stands off a face it bounds.
    pub own: f64,
    /// Edges that could not be read against one of their faces.
    pub unread: usize,
}

/// The reading, whatever the switch; `None` where the operands have no resolution.
pub(super) fn reading(solid: &BrepSolid, operands: &[&BrepSolid]) -> Option<EdgesOffFaces> {
    let bar = Bar::of(operands)?;
    let read = Reading::of(solid, None);
    Some(EdgesOffFaces { worst: read.worst, r: bar.r, own: bar.own, unread: read.unread })
}

/// The refusal for `solid`, or `None` to return it. An edge that cannot be read is passed over
/// and counted; the count prints it.
pub(super) fn refusal(solid: &BrepSolid, operands: &[&BrepSolid], scope: Option<&HashSet<u64>>) -> Option<KernelRefusal> {
    let count = crate::debug_flag!("BREP_EDGE_OFF_CARRIERS_COUNT");
    if !enabled() && !count {
        return None;
    }
    let bar = Bar::of(operands)?;
    let reading = Reading::of(solid, scope);
    if count && reading.unread > 0 {
        eprintln!("EDGEOFFCARRIERS unread {} edge(s)", reading.unread);
    }
    let (id, off) = reading.worst.filter(|(_, off)| *off > bar.with_weld_floor())?;
    let (r, bar) = (bar.r, bar.with_weld_floor());
    if count {
        eprintln!("EDGEOFFCARRIERS edge {id} off {off:.3e} r {r:.3e} bar {bar:.3e}");
    }
    enabled().then(|| {
        KernelRefusal::internal(
            KernelStage::Validate,
            "edge_off_carriers",
            format!("boolean assembly: edge {id} stands {off:.3e} off a face it bounds, past the {bar:.3e} the inputs allow (resolution {r:.3e})"),
        )
    })
}

