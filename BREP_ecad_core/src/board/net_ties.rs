//! Net ties: copper a footprint draws to join pads of different nets on
//! purpose.
//!
//! The nets stay apart. What a tie changes is only what may touch it: the pads
//! of ONE of the footprint's groups, and the tracks, vias, zones and other
//! parts' pads of those pads' nets, as KiCad 9 and 10 check them. Pads of one
//! group may touch each other too. Anything else that touches is a short, and
//! what is near keeps its clearance.

use super::{Board, Connectivity, CopperRef, Footprint};
use std::collections::{BTreeMap, BTreeSet};

/// The document version that first holds [`Footprint::net_ties`].
pub const NET_TIES_DOCUMENT_VERSION: u32 = 36;

impl Footprint {
    /// Whether pads `a` and `b` are in one net tie group.
    pub fn ties_pads(&self, a: &str, b: &str) -> bool {
        self.net_ties.iter().any(|group| group.iter().any(|n| n == a) && group.iter().any(|n| n == b))
    }
}

/// What each drawing of the board that is a net tie may touch.
#[derive(Default)]
pub(super) struct NetTies {
    drawings: BTreeMap<(usize, usize), Tie>,
}
#[derive(Clone, Default)]
struct Tie {
    /// The own pads' numbers it may touch: its group's.
    pads: BTreeSet<String>,
    /// The nets of the pads of that group it does touch.
    nets: BTreeSet<String>,
}

impl NetTies {
    /// Whether copper of `net` may lie on drawing `owner`.
    pub(super) fn takes_net(&self, owner: CopperRef, net: &str) -> bool {
        matches!(owner, CopperRef::Drawing { placement, graphic }
            if self.drawings.get(&(placement, graphic)).is_some_and(|tie| tie.nets.contains(net)))
    }
    /// Whether items `i` and `j` may touch, or lie nearer than the clearance.
    pub(super) fn allow(&self, board: &Board, conn: &Connectivity, i: usize, j: usize) -> bool {
        let (a, b) = (conn.items[i].owner, conn.items[j].owner);
        match (a, b) {
            (CopperRef::Pad { .. }, CopperRef::Pad { .. }) => board.tied_pads(a, b),
            (CopperRef::Drawing { .. }, CopperRef::Drawing { .. }) => false,
            (CopperRef::Drawing { .. }, _) => self.allow(board, conn, j, i),
            (other, CopperRef::Drawing { placement, graphic }) => {
                let Some(tie) = self.drawings.get(&(placement, graphic)) else { return false };
                match other {
                    // The part's own pad is the group's or is not, whatever its net.
                    CopperRef::Pad { placement: own, pad } if own == placement => {
                        tie.pads.contains(&board.placements[own].footprint.pads[pad].number)
                    }
                    _ => {
                        let nets = &conn.island_nets[conn.islands[i]];
                        !nets.is_empty() && nets.is_subset(&tie.nets)
                    }
                }
            }
            _ => false,
        }
    }
}

impl Board {
    /// Whether two items are pads of one part in one net tie group.
    pub(super) fn tied_pads(&self, a: CopperRef, b: CopperRef) -> bool {
        let (CopperRef::Pad { placement: p, pad: a }, CopperRef::Pad { placement: q, pad: b }) = (a, b) else { return false };
        let footprint = &self.placements[p].footprint;
        p == q && footprint.ties_pads(&footprint.pads[a].number, &footprint.pads[b].number)
    }
    /// The board's net ties: the drawings of a footprint with groups that touch
    /// pads of no more than one of them. Drawings that touch each other are one
    /// piece of copper, so what joins two groups in steps is no tie.
    pub(super) fn net_ties(&self, conn: &Connectivity) -> NetTies {
        let mut ties = NetTies::default();
        for (p, placement) in self.placements.iter().enumerate().filter(|(_, p)| !p.footprint.net_ties.is_empty()) {
            let of = |i: &usize| matches!(conn.items[*i].owner, CopperRef::Pad { placement, .. } | CopperRef::Drawing { placement, .. } if placement == p);
            let (mut drawn, pads): (Vec<usize>, Vec<usize>) = (0..conn.items.len())
                .filter(of)
                .filter(|&i| !self.is_bare_hole(conn.items[i].owner))
                .partition(|&i| matches!(conn.items[i].owner, CopperRef::Drawing { .. }));
            let touch = |i: usize, j: usize| {
                let (a, b) = (&conn.items[i], &conn.items[j]);
                a.layers.0 <= b.layers.1 && b.layers.0 <= a.layers.1 && a.shape.distance(&b.shape) <= 0.5
            };
            let number = |i: usize| match conn.items[i].owner {
                CopperRef::Pad { pad, .. } => placement.footprint.pads[pad].number.as_str(),
                _ => "",
            };
            while let Some(first) = drawn.pop() {
                let mut piece = vec![first];
                let mut next = 0;
                while let Some(&at) = piece.get(next) {
                    let same = |i: usize| conn.items[i].owner == conn.items[at].owner;
                    let (joined, rest) = drawn.into_iter().partition(|&i| same(i) || touch(i, at));
                    piece.extend::<Vec<usize>>(joined);
                    drawn = rest;
                    next += 1;
                }
                let touched: Vec<usize> = pads.iter().copied().filter(|&pad| piece.iter().any(|&i| touch(i, pad))).collect();
                let groups = &placement.footprint.net_ties;
                let has = |group: &[String], i: usize| group.iter().any(|n| n == number(i));
                let grouped: Vec<usize> = touched.into_iter().filter(|&i| groups.iter().any(|g| has(g, i))).collect();
                if grouped.is_empty() {
                    continue;
                }
                let Some(group) = groups.iter().find(|g| grouped.iter().all(|&i| has(g, i))) else { continue };
                let tie = Tie {
                    pads: group.iter().cloned().collect(),
                    nets: grouped.iter().filter_map(|&i| conn.item_nets[i].clone()).collect(),
                };
                for i in piece {
                    if let CopperRef::Drawing { graphic, .. } = conn.items[i].owner {
                        ties.drawings.insert((p, graphic), tie.clone());
                    }
                }
            }
        }
        ties
    }
}
