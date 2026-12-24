//! Plan unwrapped positioner travel before reviewing machine motion and clearance.
use super::positioner::{
    advance_index, initial, parked_delta, pass_angles, timed_rotation_rate, travel_limit,
    turn_delta,
};
use super::{CheckOptions, Phase, PositionerPass, WeldMachine};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

const MAX_RETAINED_STATES: usize = 64_000;

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub enum TravelPlanStatus {
    Proposed,
    Blocked,
    Unverified,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TravelPlan {
    pub status: TravelPlanStatus,
    pub axis: String,
    pub limits_deg: [f64; 2],
    pub maximum_deg_sec: f64,
    pub passes: Vec<TravelPass>,
    pub stop: Option<TravelStop>,
    pub excluded: Vec<TravelStop>,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TravelPass {
    pub weld: String,
    pub pass: String,
    pub start_deg: f64,
    pub end_deg: f64,
    pub parked_turn: Option<TravelTurn>,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TravelTurn {
    pub from_weld: String,
    pub turns: i8,
    pub start_deg: f64,
    pub end_deg: f64,
    pub seconds: f64,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct TravelStop {
    pub weld: String,
    pub pass: String,
    pub reason: String,
}

impl TravelStop {
    fn new(pass: &PositionerPass, reason: impl Into<String>) -> Self {
        Self {
            weld: pass.weld.clone(),
            pass: pass.key.clone(),
            reason: reason.into(),
        }
    }
}

#[derive(Clone, Copy)]
struct Choice {
    extra: i8,
    delta: f64,
    seconds: f64,
}

impl Choice {
    const HELD: Self = Self {
        extra: 0,
        delta: 0.,
        seconds: 0.,
    };
}

fn park_time(machine: &WeldMachine, pass: &PositionerPass) -> Result<f64, String> {
    let park = pass
        .unwind_before
        .as_ref()
        .ok_or("enter a park posture and duration for this seam pair")?;
    if park.park_axes.is_empty() {
        return Err("enter a park posture for this seam pair".into());
    }
    machine
        .forward_checked(&park.park_axes)
        .map_err(|error| format!("park posture: {error}"))?;
    if !park.seconds.is_finite() || park.seconds <= 0. {
        return Err("enter a positive park turn duration for this seam pair".into());
    }
    Ok(park.seconds)
}

fn choices(
    machine: &WeldMachine,
    pass: &PositionerPass,
    prior: Option<&str>,
    clock_change: f64,
    flexible: bool,
    excluded: &mut Vec<TravelStop>,
) -> Result<Vec<Choice>, String> {
    if !flexible {
        let delta = parked_delta(pass, prior, clock_change, false)?;
        return if delta == 0. {
            Ok(vec![Choice::HELD])
        } else {
            let seconds = park_time(machine, pass)?;
            let extra = pass
                .unwind_before
                .as_ref()
                .expect("validated parked turn")
                .turns;
            Ok(vec![Choice {
                extra,
                delta,
                seconds,
            }])
        };
    }
    if pass.unwind_before.is_some() {
        parked_delta(pass, prior, clock_change, true)?;
    }
    match park_time(machine, pass) {
        Ok(seconds) => Ok([0, -1, 1]
            .into_iter()
            .map(|extra| Choice {
                extra,
                delta: turn_delta(clock_change, extra),
                seconds,
            })
            .collect()),
        Err(reason) if clock_change == 0. => {
            excluded.push(TravelStop::new(pass, reason));
            Ok(vec![Choice::HELD])
        }
        Err(reason) => Err(reason),
    }
}

#[derive(Clone, Copy, Default)]
struct Cost {
    stops: usize,
    degrees: f64,
}

impl Cost {
    fn including(self, travel: f64) -> Self {
        Self {
            stops: self.stops + usize::from(travel != 0.),
            degrees: self.degrees + travel.abs(),
        }
    }

    fn cmp(self, other: Self) -> std::cmp::Ordering {
        self.stops
            .cmp(&other.stops)
            .then_with(|| self.degrees.total_cmp(&other.degrees))
    }
}

#[derive(Clone, Copy)]
struct State {
    end: f64,
    cost: Cost,
    trace: Option<usize>,
}

struct Node {
    previous: Option<usize>,
    row: TravelPass,
    cost: Cost,
}

fn rows(frontier: &BTreeMap<u64, State>, trace: &[Node]) -> Vec<TravelPass> {
    let mut selected = frontier
        .values()
        .min_by(|a, b| a.cost.cmp(b.cost))
        .and_then(|state| state.trace);
    let mut rows = Vec::new();
    while let Some(index) = selected {
        rows.push(trace[index].row.clone());
        selected = trace[index].previous;
    }
    rows.reverse();
    rows
}

fn transition(
    previous: f64,
    choice: Choice,
    sweep: f64,
    [min, max]: [f64; 2],
    maximum: f64,
) -> Result<[f64; 2], &'static str> {
    let start = advance_index(previous, choice.delta)
        .ok_or("parked turn angle exceeds the numeric range")?;
    if travel_limit(previous, start, min, max).is_some() {
        return Err("parked turn exceeds angular travel");
    }
    if choice.delta != 0.
        && timed_rotation_rate(previous, start, choice.seconds).is_none_or(|rate| rate > maximum)
    {
        return Err("parked turn exceeds the declared angular rate");
    }
    let end = advance_index(start, sweep).ok_or("pass angle exceeds the numeric range")?;
    if travel_limit(start, end, min, max).is_some() {
        return Err("full pass exceeds angular travel");
    }
    Ok([start, end])
}

/// Search fixed-order passes. Each flexible entry is the receiving weld
/// of a boundary whose existing park settings can use an alternate turn.
pub fn plan_positioner_travel(
    machine: &WeldMachine,
    phase: &Phase,
    limits: CheckOptions,
    flexible: &BTreeSet<String>,
) -> Result<TravelPlan, String> {
    if phase.positioner_passes.is_empty() {
        return Err(format!("{} has no rotating weld passes", phase.setup));
    }
    let arrivals = phase
        .positioner_passes
        .windows(2)
        .filter(|pair| pair[0].weld != pair[1].weld)
        .map(|pair| pair[1].weld.as_str())
        .collect::<BTreeSet<_>>();
    if let Some(weld) = flexible
        .iter()
        .find(|weld| !arrivals.contains(weld.as_str()))
    {
        return Err(format!(
            "{weld}: choose the receiving weld of a consecutive rotary seam pair"
        ));
    }
    let (axis, limits_deg, start) = initial(machine, phase, limits)?;
    let maximum = machine.positioner_speed_deg_sec.ok_or_else(|| {
        format!(
            "declare {} speed before planning positioner travel",
            axis.name
        )
    })?;
    let mut plan = TravelPlan {
        status: TravelPlanStatus::Proposed,
        axis: axis.name.clone(),
        limits_deg,
        maximum_deg_sec: maximum,
        passes: Vec::new(),
        stop: None,
        excluded: Vec::new(),
    };
    let mut frontier = BTreeMap::from([(
        start.to_bits(),
        State {
            end: start,
            cost: Cost::default(),
            trace: None,
        },
    )]);
    let mut trace = Vec::new();
    let mut previous = None;
    for pass in &phase.positioner_passes {
        let prior = previous.map(|(weld, _)| weld);
        let flex = prior.is_some_and(|weld| weld != pass.weld) && flexible.contains(&pass.weld);
        let inputs = pass_angles(axis, start, previous, pass, limits.pose).and_then(|angles| {
            if angles.rate.abs() > maximum {
                return Err(format!(
                    "pass requires {:.3}°/s, above {} limit {maximum:.3}°/s",
                    angles.rate.abs(),
                    axis.name
                ));
            }
            let options = choices(
                machine,
                pass,
                prior,
                angles.clock_change,
                flex,
                &mut plan.excluded,
            )?;
            Ok((angles, options))
        });
        let (angles, options) = match inputs {
            Ok(value) => value,
            Err(reason) => {
                plan.stop = Some(TravelStop::new(pass, reason));
                break;
            }
        };
        let mut next = BTreeMap::<u64, Node>::new();
        let mut excluded = BTreeSet::new();
        for state in frontier.values() {
            for &choice in &options {
                let [start_deg, end_deg] =
                    match transition(state.end, choice, angles.sweep, limits_deg, maximum) {
                        Ok(angles) => angles,
                        Err(reason) => {
                            excluded.insert(reason);
                            continue;
                        }
                    };
                let key = end_deg.to_bits();
                let cost = state.cost.including(choice.delta);
                if next
                    .get(&key)
                    .is_some_and(|known| !cost.cmp(known.cost).is_lt())
                {
                    continue;
                }
                next.insert(
                    key,
                    Node {
                        previous: state.trace,
                        cost,
                        row: TravelPass {
                            weld: pass.weld.clone(),
                            pass: pass.key.clone(),
                            start_deg,
                            end_deg,
                            parked_turn: (choice.delta != 0.).then(|| TravelTurn {
                                from_weld: prior.expect("nonzero turns follow a seam").to_owned(),
                                turns: choice.extra,
                                start_deg: state.end,
                                end_deg: start_deg,
                                seconds: choice.seconds,
                            }),
                        },
                    },
                );
            }
        }
        if next.is_empty() {
            let reasons = excluded.into_iter().collect::<Vec<_>>().join(", ");
            plan.stop = Some(TravelStop::new(
                pass,
                format!("no permitted sequence reaches this pass ({reasons})"),
            ));
            break;
        }
        if trace.len() + next.len() > MAX_RETAINED_STATES {
            plan.status = TravelPlanStatus::Unverified;
            plan.stop = Some(TravelStop::new(
                pass,
                "the travel planning state limit was reached",
            ));
            break;
        }
        frontier = next
            .into_iter()
            .map(|(key, node)| {
                let state = State {
                    end: node.row.end_deg,
                    cost: node.cost,
                    trace: Some(trace.len()),
                };
                trace.push(node);
                (key, state)
            })
            .collect();
        previous = Some((pass.weld.as_str(), angles.model_end));
    }
    if plan.stop.is_some() && plan.status == TravelPlanStatus::Proposed {
        plan.status = TravelPlanStatus::Blocked;
    }
    plan.passes = rows(&frontier, &trace);
    Ok(plan)
}
