//! `BREP_IMPRINT_SETTLED_RUN_END` with `BREP_IMPRINT_TANGENT_DEPARTURE` (default on) never costs a
//! body: the rules act only inside a boolean entered here, each on its own, and where it refuses after their rules acted, it runs once more without them.
//!
//! The rules (`imprint/settled_run_end.rs`, `imprint/tangent_departure.rs`) end a section where it
//! truly ends. A few joins that built with the end drawn to the tangent rim refuse with it, by a
//! fitted section that strays across an edge beside the tangency by more than the resolution. The
//! second run's answer, body or refusal, is the one the boolean gives with the pair off, and is
//! returned as it is.
//!
//! A body built after a rule acted is measured as well ([`Stray`]): one with an edge off a face it
//! bounds gives way to the second run's where that one is nearer its faces, or where the edge
//! stands farther off than bodies built today do.
use super::perturb_in_place::off_place;
use crate::imprint::settled_run_end;
use crate::{BooleanOperation, BrepSolid, KernelRefusal};

/// The answer of `attempt`, the whole boolean of `operands` past its entry, run with the rules and
/// where they cost it without. With the rules off, or inside a run without them, `attempt` as it is.
pub(super) fn run(
    operands: &[&BrepSolid],
    operation: BooleanOperation,
    attempt: impl Fn() -> Result<BrepSolid, KernelRefusal>,
) -> Result<BrepSolid, KernelRefusal> {
    let Some((answer, acted)) = settled_run_end::guarded(&attempt) else { return attempt() };
    if !acted {
        return answer;
    }
    let stray = match &answer {
        Ok(body) => match Stray::of(operands, body) {
            None => return answer,
            stray => stray,
        },
        Err(_) => None,
    };
    let today = settled_run_end::without(attempt);
    let kept = stray.as_ref().is_some_and(|stray| stray.keeps(&today));
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        // Reported, never a reason to refuse: `off_place` can also object to a true body.
        let reading = match (&today, operands) {
            (Ok(body), [first, second]) => off_place(first, second, operation, body, None).unwrap_or_else(|| "built in place".into()),
            (Ok(_), _) => "built".into(),
            (Err(_), _) => "refused too".into(),
        };
        match &stray {
            Some(stray) => eprintln!(
                "settled first: {operation:?} built with an edge {:.1e} off its face (r {:.1e}), without the rules {reading}{}: {}",
                stray.off.unwrap_or(f64::NAN), stray.r, today.as_ref().ok().and_then(stand_off).map_or(String::new(), |off| format!(" {off:.1e} off")),
                if kept { "kept" } else { "sent back" }
            ),
            None => eprintln!("settled first: {operation:?} refused, without the rules {reading}"),
        }
    }
    if kept { answer } else { today }
}

/// An edge of a body built with the rules that stands off a face it bounds by more than the operands
/// allow: their resolution, or what their own worst edge stands off its faces and the resolution
/// more. A body the rules let through can carry one: a join the old landing refused, and a later
/// rung built exactly, is built at once from caps whose rim was pieced together off the true circle.
struct Stray {
    /// How far the worst edge stands off; `None` where an edge could not be read.
    off: Option<f64>,
    /// What the operands' own edges stand off their faces; `None` where one could not be read.
    own: Option<f64>,
    r: f64,
}

impl Stray {
    /// Edges standing off no farther than this many resolutions are in bodies built today.
    const TODAY: f64 = 11.0;

    fn of(operands: &[&BrepSolid], body: &BrepSolid) -> Option<Self> {
        let r = brep_topology::Resolution::of(operands)?.r;
        let own = operands.iter().map(|operand| stand_off(operand)).try_fold(0.0f64, |worst, one| one.map(|one| worst.max(one)));
        let off = stand_off(body);
        let within = matches!((off, own), (Some(off), Some(own)) if off <= r.max(own + r));
        (!within).then_some(Self { off, own, r })
    }

    /// Whether the body with the rules is still the answer: the run without them is no nearer its
    /// faces by a resolution, and this one stands off no farther than bodies built today do. An edge
    /// or an operand that cannot be read is doubt, and doubt is the run without the rules.
    fn keeps(&self, today: &Result<BrepSolid, KernelRefusal>) -> bool {
        let (Some(off), Some(own)) = (self.off, self.own) else { return false };
        let nearer = today.as_ref().ok().and_then(stand_off).is_some_and(|theirs| theirs + self.r < off);
        !nearer && off <= (Self::TODAY * self.r).max(own + self.r)
    }
}

/// The farthest an edge of `body` stands from the surface of a face it bounds, at stations along it.
fn stand_off(body: &BrepSolid) -> Option<f64> {
    const STATIONS: usize = 8;
    let edges: std::collections::HashMap<u64, &crate::topology::EdgeRecord> = body.edges.iter().map(|edge| (edge.id, edge)).collect();
    let mut worst = 0.0f64;
    for face in body.shells.iter().flat_map(|shell| &shell.faces) {
        for coedge in face.loops.iter().flat_map(|loop_record| &loop_record.coedges) {
            let edge = edges.get(&coedge.edge_id)?;
            if edge.degenerate {
                continue;
            }
            for station in 0..=STATIONS {
                let point = edge.curve.evaluate(edge.t0 + (edge.t1 - edge.t0) * station as f64 / STATIONS as f64).ok()?;
                worst = worst.max(brep_geometry::project_point_to_surface(&face.surface, point).ok()?.distance);
            }
        }
    }
    Some(worst)
}

