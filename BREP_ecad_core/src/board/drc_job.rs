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
    /// The refill: whether to run it, its solved zones so far, and the error
    /// that stopped it.
    refill: bool,
    fill_profile: Option<Result<Option<ProfileBoundary>, String>>,
    fill_conn: Option<Connectivity>,
    solved: Vec<(Vec<FillPiece>, ZoneReport)>,
    reports: Option<Vec<ZoneReport>>,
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
        let refill = refill && !board.zones.is_empty();
        Self {
            board,
            netlist,
            refill,
            fill_profile: None,
            fill_conn: None,
            solved: vec![],
            reports: None,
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

    /// Whether the board is small enough to check in one go without the user
    /// seeing a pause: a few hundred pieces of copper and a modest pour.
    pub fn is_small(&self) -> bool {
        let copper = self.board.placements.iter().map(|p| p.footprint.pads.len()).sum::<usize>()
            + self.board.tracks.len()
            + self.board.vias.len();
        let fill: usize = self
            .board
            .zones
            .iter()
            .flat_map(|z| &z.fill)
            .map(|piece| piece.outer.len() + piece.holes.iter().map(Vec::len).sum::<usize>())
            .sum();
        copper < 1_500 && fill < 20_000
    }

    pub fn is_finished(&self) -> bool {
        self.finished
    }

    /// The steps the job takes: the refill's preparation, one per zone and
    /// putting them in place; then the check's preparation, one per stage, and
    /// sorting.
    fn total(&self) -> usize {
        let zones = self.board.zones.len();
        let refill = if self.refill { zones + 2 } else { 0 };
        refill + 1 + 4 + zones + 1
    }

    pub fn progress(&self) -> DrcProgress {
        let zones = self.board.zones.len();
        let doing = if self.finished {
            "Done".to_owned()
        } else if self.refill && self.reports.is_none() {
            match self.fill_conn {
                None => "Preparing the zone refill".to_owned(),
                Some(_) if self.solved.len() < zones => format!("Refilling zone {} of {zones}", self.solved.len() + 1),
                Some(_) => "Putting the refilled zones in place".to_owned(),
            }
        } else if self.conn.is_none() && self.boundary.is_none() {
            "Finding the copper's connections".to_owned()
        } else {
            match self.stages.get(self.next_stage) {
                Some(DrcStage::Pairs) => "Checking copper against copper".to_owned(),
                Some(DrcStage::Zone(z)) => format!("Checking zone {} of {zones}", z + 1),
                Some(DrcStage::Edges) => "Checking edges, track widths and courtyards".to_owned(),
                Some(DrcStage::Holes) => "Checking layers, rings and holes".to_owned(),
                Some(DrcStage::Nets) => "Checking pins, stitching and connections".to_owned(),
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
        if self.refill && self.reports.is_none() {
            return self.advance_refill();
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

    /// As [`Board::fill_zones`], a zone a step.
    fn advance_refill(&mut self) {
        let failed = |board: &Board, error: &str| Some(board.unfilled_reports(error));
        match (&self.fill_profile, &self.fill_conn) {
            (None, _) => {
                let profile = self.board.curved_boundary();
                if let Err(error) = &profile {
                    self.reports = failed(&self.board, error);
                    return;
                }
                self.fill_conn = Some(self.board.connectivity_of(&self.netlist, false));
                self.fill_profile = Some(profile);
            }
            (Some(Ok(profile)), Some(conn)) if self.solved.len() < self.board.zones.len() => {
                let stitch = stitching(&self.board, conn);
                let drills = self.board.drills(conn, &stitch);
                match self.board.solve_zone(profile.as_ref(), conn, &stitch, &drills, self.solved.len()) {
                    Ok(solved) => self.solved.push(solved),
                    Err(error) => self.reports = failed(&self.board, &error),
                }
            }
            _ => {
                let solved = std::mem::take(&mut self.solved);
                self.reports = Some(self.board.take_fills(solved));
                self.fill_conn = None;
            }
        }
    }

    /// The findings, once finished.
    pub fn finish(self) -> Option<DrcOutcome> {
        self.finished.then_some(DrcOutcome { board: self.board, reports: self.reports, violations: self.violations })
    }
}
