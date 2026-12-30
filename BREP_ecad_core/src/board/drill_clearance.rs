//! Drill-to-copper checks use the drill's copper-layer span, including its ends.

use super::{
    Board, Connectivity, CopperItem, CopperRef, FillPiece, Shape, Violation, ViolationKind,
    layer_name, zones,
};
use crate::{Netlist, Point, Uuid};
use std::collections::{BTreeMap, BTreeSet};

/// How far short of the hole-to-copper clearance a gap may be and still meet
/// it, in micrometres.
const HOLE_GAP_SLACK: f64 = 0.5;

pub(super) struct Drill<'a> {
    pub(super) hole: CopperItem,
    pub(super) net: Option<&'a str>,
    plated_island: Option<usize>,
}

/// A copper object named by a drilling check. Track segments are grouped by
/// track so the existing unplated-hole check can own a finding it already made.
#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub(super) enum CopperTarget {
    Item((u8, usize, usize)),
    Zone(usize),
}

impl Board {
    pub(super) fn drills<'a>(
        &self,
        bare: &'a Connectivity,
        stitch: &'a zones::Stitching,
    ) -> Vec<Drill<'a>> {
        let islands: BTreeMap<CopperRef, usize> = bare
            .items
            .iter()
            .zip(&bare.islands)
            .filter(|(item, _)| !matches!(item.owner, CopperRef::Track { .. }))
            .map(|(item, &island)| (item.owner, island))
            .collect();
        self.drilled_holes()
            .into_iter()
            .map(|(hole, plated)| {
                let plated_island = if plated {
                    islands.get(&hole.owner).copied()
                } else {
                    None
                };
                let net = plated_island.and_then(|i| bare.island_net(i).or_else(|| stitch.net(i)));
                Drill {
                    hole,
                    net,
                    plated_island,
                }
            })
            .collect()
    }

    pub(super) fn hole_to_copper_findings(
        &self,
        netlist: &Netlist,
        conn: &Connectivity,
        references: &BTreeMap<Uuid, String>,
        reported_holes: &BTreeSet<(CopperRef, CopperTarget)>,
    ) -> Vec<Violation> {
        // A stale zone touching a drill's pad must not determine the drill's net.
        let bare;
        let bare = if self.zones.is_empty() {
            conn
        } else {
            bare = self.connectivity_of(netlist, false);
            &bare
        };
        let stitch = zones::stitching(self, bare);
        let drills = self.drills(bare, &stitch);
        if drills.is_empty() {
            return vec![];
        }
        let clearance = self.rules.hole_to_copper_clearance.max(0);
        // KiCad 9 and 10 pass a gap half a micrometre short of the rule (0.1995 mm
        // against 0.2 mm) and flag one 0.6 short, so a gap that meets the rule
        // to within that is no finding.
        let too_close = |gap: f64| gap == 0. || gap < f64::from(clearance) - HOLE_GAP_SLACK;
        let copper: Vec<_> = bare
            .items
            .iter()
            .zip(&bare.islands)
            .map(|(item, &island)| {
                let net = bare.island_net(island).or_else(|| stitch.net(island));
                (item, island, net, item.shape.bounds())
            })
            .collect();
        let mut findings = vec![];
        let mut report = |drill: &Drill<'_>, copper: &str, gap: f64| {
            findings.push(Violation {
                kind: ViolationKind::HoleToCopper,
                message: format!(
                    "{} drill to {copper}: {:.3} mm gap, {:.3} mm hole-to-copper clearance required",
                    self.describe(drill.hole.owner, references),
                    gap / 1000.,
                    f64::from(clearance) / 1000.,
                ),
                at: drill.hole.shape.center(),
            });
        };
        for drill in &drills {
            let band = expanded_bounds(&drill.hole.shape, clearance);
            let mut reported = BTreeSet::new();
            for &(item, island, net, bounds) in &copper {
                let target = super::object_key(item.owner);
                if !bounds_overlap(band, bounds)
                    || !drill.hole.shares_layer(item)
                    || drill.hole.owner == item.owner
                    || drill.plated_island == Some(island)
                    || drill.net.is_some() && drill.net == net
                    || reported_holes.contains(&(drill.hole.owner, CopperTarget::Item(target)))
                {
                    continue;
                }
                // Drawn copper too near a plated hole's own copper is reported
                // against that, once, as KiCad 9 and 10 do.
                if matches!(item.owner, CopperRef::Drawing { .. })
                    && drill.plated_island.is_some()
                    && let Some(ring) = bare.items.iter().find(|i| i.owner == drill.hole.owner)
                    && ring.shape.distance(&item.shape) + 0.5 < f64::from(self.rules.clearance_between_nets(drill.net, None).0)
                {
                    continue;
                }
                let from = drill.hole.layers.0.max(item.layers.0);
                let to = drill.hole.layers.1.min(item.layers.1);
                let layer = match item.owner {
                    CopperRef::Pad { placement, pad } => {
                        let pad = &self.placements[placement].footprint.pads[pad];
                        let Some(layer) =
                            (from..=to).find(|&l| pad.has_copper_on(l, self.layer_count))
                        else {
                            continue;
                        };
                        layer
                    }
                    _ => from,
                };
                let gap = drill.hole.shape.distance(&item.shape);
                if too_close(gap) && reported.insert(target) {
                    let copper =
                        self.describe_on(item.owner, &bare.island_nets[island], references);
                    let copper = match item.owner {
                        CopperRef::Track { .. } | CopperRef::Drawing { .. } => copper,
                        _ => format!("{copper} on {}", layer_name(layer, self.layer_count)),
                    };
                    report(drill, &copper, gap);
                }
            }
        }
        for (z, zone) in self.zones.iter().enumerate() {
            let label = zones::describe(zone, self.layer_count);
            let mut reported = BTreeSet::new();
            for piece in &zone.fill {
                let bounds = piece.bounds();
                let holes: Vec<_> = piece
                    .holes
                    .iter()
                    .filter_map(|ring| {
                        super::bounds_of(ring).map(|bounds| (ring.as_slice(), bounds))
                    })
                    .collect();
                for drill in &drills {
                    let (from, to) = drill.hole.layers;
                    if !(from..=to).contains(&zone.layer)
                        || drill.net == Some(zone.net.as_str())
                        || reported.contains(&drill.hole.owner)
                        || reported_holes.contains(&(drill.hole.owner, CopperTarget::Zone(z)))
                    {
                        continue;
                    }
                    let band = expanded_bounds(&drill.hole.shape, clearance);
                    if !bounds_overlap(band, bounds) {
                        continue;
                    }
                    let gap = pour_gap(piece, &holes, &drill.hole.shape, band);
                    if too_close(gap) {
                        reported.insert(drill.hole.owner);
                        report(drill, &label, gap);
                    }
                }
            }
        }
        findings
    }
}

type Bounds = (Point, Point);

fn expanded_bounds(shape: &Shape, clearance: i32) -> Bounds {
    let (min, max) = shape.bounds();
    (
        Point::new(min.x - clearance, min.y - clearance),
        Point::new(max.x + clearance, max.y + clearance),
    )
}

fn bounds_overlap((a, b): Bounds, (c, d): Bounds) -> bool {
    a.x <= d.x && c.x <= b.x && a.y <= d.y && c.y <= b.y
}

/// Measure only edges within the clearance band. A drilled shape wholly in
/// copper touches no ring, so also test whether its centre lies in copper.
fn pour_gap(piece: &FillPiece, holes: &[(&[Point], Bounds)], drill: &Shape, band: Bounds) -> f64 {
    if piece.profile.is_some() { return piece.distance(drill); }
    let nearby = || {
        holes
            .iter()
            .filter(|(_, bounds)| bounds_overlap(band, *bounds))
    };
    let centre = drill.center();
    if super::polygon_contains(&piece.outer, centre)
        && !nearby().any(|(ring, _)| super::polygon_contains(ring, centre))
    {
        return 0.;
    }
    std::iter::once(piece.outer.as_slice())
        .chain(nearby().map(|(ring, _)| *ring))
        .flat_map(super::ring_edges)
        .filter(|&(a, b)| {
            bounds_overlap(
                band,
                (
                    Point::new(a.x.min(b.x), a.y.min(b.y)),
                    Point::new(a.x.max(b.x), a.y.max(b.y)),
                ),
            )
        })
        .map(|(a, b)| Shape::segment(a, b, 0).distance(drill))
        .fold(f64::INFINITY, f64::min)
}
