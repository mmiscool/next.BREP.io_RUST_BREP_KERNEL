//! `BREP_BENT_RIM_CUT` (default off) never costs a body: the rule acts only inside a boolean entered
//! here, and the boolean is made once more without it where the rule put an end on a rim and the
//! boolean, or an attempt within it, then refuses, and where the rule cannot tell a hit from such an end
//! (`imprint/bent_rim.rs`). That run's answer, body or refusal, is the one given with the switch
//! off, and is returned as it is. No row and no shape is asked for by name.
//!
//! Every public boolean enters here, so that one pair is answered alike by all of them. Only the
//! outermost decides: a boolean asked for within another runs with the rule as that one does, and
//! what the rule did in it is told to that one. So a second run starts as the first did, with no
//! boolean around it whose state it could take over, and what the first left is dropped with it
//! ([`Left`]).
use super::ball_align::off_pole;
use crate::accept::{restore_repairs, take_crossing_repairs, CrossingRepairRecord};
use crate::imprint::bent_rim;
use crate::{lost_cut, BooleanOperation, BrepSolid, KernelRefusal, PcurveFitScope, PolylineFitScope};

/// The answer of `attempt`, a whole boolean of `operands` by the public `road`, each run of it in scopes of its own.
pub(super) fn run<T>(
    road: &str,
    operands: &[&BrepSolid],
    operation: BooleanOperation,
    attempt: impl Fn() -> Result<T, KernelRefusal>,
) -> Result<T, KernelRefusal> {
    entered(&(road, operation), || {
        let _one = off_pole::scope();
        let _seen = lost_cut::contact::scope(operands.iter().copied());
        attempt()
    })
}

/// The answer of `attempt`, which is run as it is with the switch off or inside another entry.
pub(super) fn entered<T>(
    what: &dyn std::fmt::Debug,
    attempt: impl Fn() -> Result<T, KernelRefusal>,
) -> Result<T, KernelRefusal> {
    if !bent_rim::outermost() {
        return bent_rim::attempted(attempt);
    }
    let told = crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES");
    let clock = || told.then(web_time::Instant::now);
    let ms = |from: Option<web_time::Instant>| from.map_or(0.0, |from| from.elapsed().as_secs_f64() * 1e3);
    let (left, started) = (Left::open(), clock());
    let (answer, noted) = bent_rim::guarded(|| bent_rim::attempted(&attempt));
    if !(noted.in_doubt || noted.refused) {
        left.keep();
        if noted.acted && told {
            eprintln!("bent rim kept: {what:?}; {:.1} ms", ms(started));
        }
        return answer;
    }
    left.drop_it();
    let (first_ms, started) = (ms(started), clock());
    let today = bent_rim::without(attempt);
    if told {
        let built = |built: bool| if built { "built" } else { "refused" };
        eprintln!(
            "bent rim first: {what:?} {}, {}; as without the rule: {}; {first_ms:.1} ms and {:.1} ms",
            if noted.in_doubt { "in doubt" } else if answer.is_ok() { "refused within" } else { "not in doubt" }, built(answer.is_ok()), built(today.is_ok()), ms(started),
        );
    }
    today
}

/// What a run tells its caller beside its answer: the fits it made and the crossings it repaired.
struct Left {
    pcurves: PcurveFitScope,
    polylines: PolylineFitScope,
    /// The caller's own repairs, put back in either case.
    repairs: Vec<CrossingRepairRecord>,
}

impl Left {
    fn open() -> Self {
        Self { pcurves: PcurveFitScope::open(), polylines: PolylineFitScope::open(), repairs: take_crossing_repairs() }
    }

    fn keep(mut self) {
        self.polylines.close();
        self.pcurves.close();
        self.repairs.extend(take_crossing_repairs());
        restore_repairs(self.repairs);
    }

    fn drop_it(self) {
        restore_repairs(self.repairs);
    }
}


