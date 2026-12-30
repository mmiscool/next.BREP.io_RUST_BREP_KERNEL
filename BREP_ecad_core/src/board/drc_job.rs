//! The design rule check as a job a frame at a time: refill the zones, then
//! check, one step per call, so the board view can show its progress and stop
//! it. The web build has no threads, so the view steps it between frames, the
//! way it steps [`crate::autoroute::RouteJob`].
//!
//! The job does what [`Board::fill_zones`] then [`Board::drc`] do, on a copy of
//! the board taken when it starts, by the same code: the refill solves each
//! zone from the board as it stood ([`Board::solve_zone`]) and puts them all in
//! place at the end ([`Board::take_fills`]); the check runs
//! [`Board::drc_stages`] in order and sorts the findings, which is all
//! [`Board::drc`] does.
use super::profile::ProfileBoundary;
use super::zones::{FillPiece, ZoneReport, stitching};
use super::{Board, Connectivity, DrcStage, Violation, ViolationKind, drc_references, sort_findings};
use crate::{Netlist, Point, Uuid};
use std::collections::BTreeMap;

/// Where a design rule check job stands.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DrcProgress {
    /// Steps done, of `total`.
    pub done: usize,
    pub total: usize,
    /// What the next step does, in words.
    pub doing: String,
}

/// A design rule check over a copy of the board, a step at a time.
pub struct DrcJob {
    board: Board,
    netlist: Netlist,
    /// The refill, when it is asked for.
    refill: Option<Refill>,
    /// The check.
    boundary: Option<Result<Option<ProfileBoundary>, String>>,
    conn: Option<Connectivity>,
    references: BTreeMap<Uuid, String>,
    stages: Vec<DrcStage>,
    next_stage: usize,
    violations: Vec<Violation>,
    finished: bool,
    done: usize,
}

/// Whether a board is small enough to refill and check in one go without the
/// user seeing a pause: a few hundred pieces of copper and a modest pour.
pub fn checks_at_once(board: &Board) -> bool {
    let copper = board.placements.iter().map(|p| p.footprint.pads.len()).sum::<usize>() + board.tracks.len() + board.vias.len();
    let fill: usize = board
        .zones
        .iter()
        .flat_map(|z| &z.fill)
        .map(|piece| piece.outer.len() + piece.holes.iter().map(Vec::len).sum::<usize>())
        .sum();
    copper < 1_500 && fill < 20_000
}

/// What a finished job found.
pub struct DrcOutcome {
    /// The board the findings are of: the copy, refilled.
    pub board: Board,
    /// Each zone's refill report, when the board has zones.
    pub reports: Option<Vec<ZoneReport>>,
    pub violations: Vec<Violation>,
}

impl DrcJob {
    /// A check of `board` against `netlist`, refilling its zones first when
    /// `refill` (as the board view's button does).
    pub fn new(board: Board, netlist: Netlist, refill: bool) -> Self {
        let refill = (refill && !board.zones.is_empty()).then(Refill::default);
        Self {
            board,
            netlist,
            refill,
            boundary: None,
            conn: None,
            references: BTreeMap::new(),
            stages: vec![],
            next_stage: 0,
            violations: vec![],
            finished: false,
            done: 0,
        }
    }

    /// Whether the board is small enough to check in one go
    /// ([`checks_at_once`]).
    pub fn is_small(&self) -> bool {
        checks_at_once(&self.board)
    }

    pub fn is_finished(&self) -> bool {
        self.finished
    }

    /// The steps the job takes: the refill's preparation, one per zone and
    /// putting them in place; then the check's preparation, one per stage, and
    /// sorting.
    fn total(&self) -> usize {
        let zones = self.board.zones.len();
        let refill = if self.refill.is_some() { zones + 2 } else { 0 };
        refill + 1 + 5 + zones + 1
    }

    pub fn progress(&self) -> DrcProgress {
        let zones = self.board.zones.len();
        let doing = if self.finished {
            "Done".to_owned()
        } else if let Some(refill) = self.refill.as_ref().filter(|r| !r.is_finished()) {
            refill.doing(zones)
        } else if self.conn.is_none() && self.boundary.is_none() {
            "Finding the copper's connections".to_owned()
        } else {
            match self.stages.get(self.next_stage) {
                Some(DrcStage::Pairs) => "Checking copper against copper".to_owned(),
                Some(DrcStage::Zone(z)) => format!("Checking zone {} of {zones}", z + 1),
                Some(DrcStage::Edges) => "Checking edges, track widths and courtyards".to_owned(),
                Some(DrcStage::Holes) => "Checking layers, rings and holes".to_owned(),
                Some(DrcStage::Nets) => "Checking pins, stitching and connections".to_owned(),
                Some(DrcStage::Legend) => "Checking the silkscreen".to_owned(),
                None => "Sorting the findings".to_owned(),
            }
        };
        let total = self.total();
        // A refill that fails skips its zones, so a finished job reads full.
        let done = if self.finished { total } else { self.done.min(total - 1) };
        DrcProgress { done, total, doing }
    }

    /// Take one step. Returns the progress after it.
    pub fn step(&mut self) -> DrcProgress {
        if !self.finished {
            self.advance();
            self.done += 1;
        }
        self.progress()
    }

    /// Every remaining step, at once.
    pub fn run_to_end(&mut self) {
        while !self.finished {
            self.step();
        }
    }

    fn advance(&mut self) {
        if let Some(refill) = self.refill.as_mut().filter(|r| !r.is_finished()) {
            return refill.step(&mut self.board, &self.netlist);
        }
        if self.boundary.is_none() {
            let boundary = self.board.curved_boundary();
            if boundary.is_ok() {
                self.conn = Some(self.board.connectivity(&self.netlist));
                self.references = drc_references(&self.netlist);
                self.stages = self.board.drc_stages();
            }
            self.boundary = Some(boundary);
            return;
        }
        match self.boundary.as_ref().unwrap() {
            // As [`Board::drc`]: an outline the check cannot read is its one
            // finding.
            Err(message) => {
                self.violations =
                    vec![Violation { kind: ViolationKind::BoardEdge, message: message.clone(), at: Point::default() }];
                self.finished = true;
            }
            Ok(profile) => {
                let conn = self.conn.as_ref().unwrap();
                match self.stages.get(self.next_stage).copied() {
                    Some(stage) => {
                        match profile {
                            Some(profile) => self.board.drc_stage(
                                stage,
                                &self.netlist,
                                profile,
                                conn,
                                &self.references,
                                &mut self.violations,
                            ),
                            None => self.board.drc_stage(
                                stage,
                                &self.netlist,
                                &self.board,
                                conn,
                                &self.references,
                                &mut self.violations,
                            ),
                        }
                        self.next_stage += 1;
                    }
                    None => {
                        sort_findings(&mut self.violations);
                        self.finished = true;
                    }
                }
            }
        }
    }

    /// The findings, once finished.
    pub fn finish(self) -> Option<DrcOutcome> {
        let reports = self.refill.and_then(|r| r.reports);
        self.finished.then_some(DrcOutcome { board: self.board, reports, violations: self.violations })
    }
}

/// [`Board::fill_zones`] a zone a step, on a board its caller keeps: preparing,
/// one step per zone, then putting the fills in place, as one, in the last.
#[derive(Default)]
pub struct Refill {
    profile: Option<Result<Option<ProfileBoundary>, String>>,
    conn: Option<Connectivity>,
    /// Each zone's new fill, by zone index, solved in [`Board::zone_fill_order`].
    solved: Vec<Option<(Vec<FillPiece>, ZoneReport)>>,
    /// How many zones are solved.
    done: usize,
    reports: Option<Vec<ZoneReport>>,
    failed: bool,
}

impl Refill {
    pub fn is_finished(&self) -> bool {
        self.reports.is_some()
    }

    /// Whether the refill failed, as [`Board::try_fill_zones`] does, leaving
    /// every zone as it was.
    pub fn failed(&self) -> bool {
        self.failed
    }

    /// Each zone's report, once finished.
    pub fn reports(&self) -> Option<&[ZoneReport]> {
        self.reports.as_deref()
    }

    /// The steps it takes for a board with `zones` zones.
    pub fn steps(zones: usize) -> usize {
        zones + 2
    }

    fn doing(&self, zones: usize) -> String {
        match self.conn {
            None => "Preparing the zone refill".to_owned(),
            Some(_) if self.done < zones => format!("Refilling zone {} of {zones}", self.done + 1),
            Some(_) => "Putting the refilled zones in place".to_owned(),
        }
    }

    /// One step of refilling `board` against `netlist`; the board changes only
    /// in the last.
    pub fn step(&mut self, board: &mut Board, netlist: &Netlist) {
        let fail = |this: &mut Self, board: &Board, error: &str| {
            this.reports = Some(board.unfilled_reports(error));
            this.failed = true;
        };
        if self.is_finished() {
            return;
        }
        match (&self.profile, &self.conn) {
            (None, _) => {
                let profile = board.curved_boundary();
                if let Err(error) = &profile {
                    return fail(self, board, error);
                }
                self.conn = Some(board.connectivity_of(netlist, false));
                self.profile = Some(profile);
            }
            (Some(Ok(profile)), Some(conn)) if self.done < board.zones.len() => {
                if self.solved.len() != board.zones.len() {
                    self.solved = vec![None; board.zones.len()];
                }
                let index = board.zone_fill_order()[self.done];
                let stitch = stitching(board, conn);
                let drills = board.drills(conn, &stitch);
                let above = super::zones::solved_fills(&self.solved);
                match board.solve_zone(profile.as_ref(), conn, &stitch, &drills, index, &above) {
                    Ok(solved) => {
                        self.solved[index] = Some(solved);
                        self.done += 1;
                    }
                    Err(error) => fail(self, board, &error),
                }
            }
            _ => {
                let solved = std::mem::take(&mut self.solved);
                self.reports = Some(board.take_fills(solved.into_iter().map(|fill| fill.expect("every zone is solved")).collect()));
                self.conn = None;
                self.done = 0;
            }
        }
    }
}
