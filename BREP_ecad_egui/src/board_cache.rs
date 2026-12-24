//! The board's copper connectivity and ratsnest, kept between frames.
//!
//! The board view needs both on every frame (the unrouted count, the airwires
//! it paints, the clearance of a draft leg), and on a 740-part board building
//! them took seconds. A frame that changes nothing the answer reads now reuses
//! the last one. The key is the exact input: the whole [`Board`] and the pin
//! to net map the netlist contributes ([`pin_nets`], all that
//! [`Board::connectivity`] reads of it), compared for equality every frame.
//! There is no revision counter to trust and no time limit: any change to
//! either, however it was made, rebuilds both.
use brep_ecad_core::Netlist;
use brep_ecad_core::Uuid;
use brep_ecad_core::board::{Airwire, Board, Connectivity, pin_nets};
use std::collections::BTreeMap;
use std::sync::Arc;

/// What the board's copper connects, and the connections still to route.
pub(crate) struct Copper {
    pub conn: Connectivity,
    pub airwires: Vec<Airwire>,
}

/// The inputs of the last build and what it made.
#[derive(Default)]
pub(crate) struct CopperCache {
    last: Option<(Board, BTreeMap<(Uuid, String), String>, Arc<Copper>)>,
}

impl CopperCache {
    /// `board`'s connectivity and ratsnest under `netlist`: the last build's
    /// when neither input differs from it, else a new one.
    /// The last build, when neither input differs from it.
    pub(crate) fn peek(&self, board: &Board, netlist: &Netlist) -> Option<Arc<Copper>> {
        let (b, p, copper) = self.last.as_ref()?;
        (b == board && *p == pin_nets(netlist)).then(|| copper.clone())
    }
    pub(crate) fn get(&mut self, board: &Board, netlist: &Netlist) -> Arc<Copper> {
        let pins = pin_nets(netlist);
        if let Some((b, p, copper)) = &self.last
            && b == board
            && *p == pins
        {
            return copper.clone();
        }
        let conn = board.connectivity(netlist);
        let airwires = board.ratsnest(&conn);
        let copper = Arc::new(Copper { conn, airwires });
        self.last = Some((board.clone(), pins, copper.clone()));
        copper
    }
}
