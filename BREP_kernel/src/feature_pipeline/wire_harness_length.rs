//! Fixed wire length — a connection's `length` holds the routed wire to a set
//! arc length by letting the splines it runs along take up the slack.
//!
//! # What is solved
//!
//! The router first routes every connection on the splines AS DRAWN (the taut
//! route: a set length never changes which path wins). Then, in block order,
//! every connection that sets a `length` is held:
//!
//! 1. Its set length is evaluated against the document's expressions (a plain
//!    number or `cable_len + 20`); a failure or a non-positive value is the
//!    `length-invalid` status.
//! 2. The route as it stands is measured. A route LONGER than the set length
//!    (by more than [`LENGTH_TOLERANCE`]) is refused — `length-short`, naming
//!    the shortfall in mm. The drawn route is the shortest the wire can lie:
//!    the router never pulls a spline tighter than drawn, so a wire is never
//!    silently stretched.
//! 3. Otherwise the slack is taken up by every spline on the route that no
//!    earlier held wire has already shaped (one slack parameter for all of
//!    them, see below). A route with slack and nothing left to shape is
//!    `length-conflict`, naming the wire that holds its splines.
//! 4. The solved shape must not bend tighter than the wire's minimum bend
//!    radius: its own `bendRadius` when set, and never less than the bundle's
//!    own radius on that spline (the bundle solid cannot be swept tighter). A
//!    bend the drawn spline already had is the drawing's (the bundle row
//!    reports it); only a bend the slack MADE tighter refuses, as
//!    `length-bend`.
//!
//! A held spline carries every wire bundled on it, so a wire riding along a
//! spline another wire holds reads the held (longer) length — the report's
//! lengths are always measured off the solved curves, never copied from the
//! set value.
//!
//! # The slack shape (the decision, documented)
//!
//! The wire SAGS under gravity, world −Z. Every Hermite span of a held spline
//! (the curved piece between two anchors' straight extension runs) is displaced
//! by `a · w(t) · n`, where
//!
//! * `w(t) = 256 t⁴(1−t)⁴` — zero, with zero slope and zero curvature, at both
//!   span ends, so the anchors, the ports' straight extension runs and the
//!   tangent continuity at every anchor are untouched, and the clips
//!   (waypoints) stay where they are; `w(½) = 1`, so `a` is the sag at
//!   mid-span. The fourth power is deliberate: a spline's Hermite span moves
//!   slowly at its ends (its tangent is three tenths of the chord), and the
//!   square `16t²(1−t)²` put its whole bend there — 0.2 mm of slack on a 6 mm
//!   span bent to a radius of 0.15 mm; the fourth power keeps it at 2.1 mm;
//! * `n` is gravity's component square to the span's chord (when the chord is
//!   vertical, the span's own bulge direction, else any square direction);
//! * `a = α · |chord|`, one `α ≥ 0` shared by every shaped span, so slack is
//!   spread in proportion to the spans' sizes.
//!
//! A cubic plus `a·w(t)·n` is EXACTLY a degree-8 Bézier: degree-elevate the
//! cubic and add `(128/35)·a·n` to its middle control point
//! (`w = (128/35)·B₄⁸`).
//! The arc length of the family is convex in `α` and grows without bound, so a
//! bisection on `α` meets any set length at or above the drawn length; it stops
//! inside [`LENGTH_TOLERANCE`].

use super::{
    bundle_diameter, chain_length, RouteResult, RouteStatus, WireHarnessConnection, MIN_DIAMETER,
};
use crate::feature_pipeline::Env;
use crate::{NurbsCurve, Vec3, Vec4};

/// How close a held wire's measured length must come to its set length, in
/// model units (mm). The bisection lands far inside it; it is also the slack
/// under which a set length counts as "met as drawn" and below which a longer
/// route is not a shortfall.
pub const LENGTH_TOLERANCE: f64 = 1e-6;
/// The world direction a wire sags in.
const GRAVITY: Vec3 = Vec3 { x: 0.0, y: 0.0, z: -1.0 };
/// A span whose chord is shorter than this takes no slack.
const MIN_CHORD: f64 = 1e-9;
/// Curvature samples per shaped span for the bend-radius check.
const CURVATURE_SAMPLES: usize = 96;

/// A connection's evaluated length settings.
#[derive(Debug, Clone, PartialEq)]
pub(crate) struct LengthSpec {
    /// `None` when the wire sets no length (it routes free).
    pub set: Option<Result<f64, String>>,
    /// The wire's minimum bend radius when it sets one.
    pub bend: Option<Result<f64, String>>,
}

impl LengthSpec {
    /// Evaluate a connection's `length` and `bendRadius` (each a number or an
    /// expression string; absent, null or an empty string means unset).
    pub fn evaluate(connection: &WireHarnessConnection, env: &Env) -> Self {
        Self {
            set: evaluate_value(connection.length.as_ref(), env),
            bend: evaluate_value(connection.bend_radius.as_ref(), env),
        }
    }

    /// Fold into a fingerprint: a set length or bend edit must re-solve.
    pub fn hash_into(&self, hasher: &mut impl std::hash::Hasher) {
        use std::hash::Hash;
        for value in [&self.set, &self.bend] {
            match value {
                None => 0u8.hash(hasher),
                Some(Ok(number)) => {
                    1u8.hash(hasher);
                    number.to_bits().hash(hasher);
                }
                Some(Err(error)) => {
                    2u8.hash(hasher);
                    error.hash(hasher);
                }
            }
        }
    }
}

fn evaluate_value(value: Option<&serde_json::Value>, env: &Env) -> Option<Result<f64, String>> {
    match value? {
        serde_json::Value::Null => None,
        serde_json::Value::Number(number) => Some(
            number
                .as_f64()
                .filter(|v| v.is_finite())
                .ok_or_else(|| "not a finite number".to_string()),
        ),
        serde_json::Value::String(text) if text.trim().is_empty() => None,
        serde_json::Value::String(text) => Some(env.eval(text.trim()).and_then(|v| {
            if v.is_finite() {
                Ok(v)
            } else {
                Err(format!("'{text}' is not a finite number"))
            }
        })),
        other => Some(Err(format!("must be a number or an expression, found {other}"))),
    }
}

/// One Hermite span of a segment chain as the solver shapes it.
#[derive(Debug, Clone)]
struct Span {
    /// The piece's index in the chain.
    piece: usize,
    /// The degree-8 control points at zero sag (the cubic, elevated).
    base: [Vec3; 9],
    /// Displacement of the middle control point per unit of `α`:
    /// `(128/35)·|chord|·n`.
    lift: Vec3,
}

impl Span {
    fn curve(&self, alpha: f64) -> Option<NurbsCurve> {
        let mut points = self.base;
        points[4] = points[4].add(self.lift.scale(alpha));
        let mut knots = vec![0.0; 9];
        knots.extend([1.0; 9]);
        NurbsCurve::new(
            8,
            knots,
            points.iter().map(|p| Vec4::from_point(*p, 1.0)).collect(),
        )
        .ok()
    }
}

/// The spans of a chain that can take slack: every non-rational single cubic
/// Bézier piece (a spline's Hermite span) with a chord longer than
/// [`MIN_CHORD`]. Straight pieces (the anchors' extension runs) never move.
fn spans_of(chain: &[NurbsCurve]) -> Vec<Span> {
    let mut spans = Vec::new();
    for (piece, curve) in chain.iter().enumerate() {
        if curve.degree != 3 || curve.control_points.len() != 4 {
            continue;
        }
        if curve.control_points.iter().any(|p| (p.w - 1.0).abs() > 1e-12) {
            continue;
        }
        let Ok(points) = curve
            .control_points
            .iter()
            .map(|p| p.point())
            .collect::<Result<Vec<_>, _>>()
        else {
            continue;
        };
        let chord = points[3].sub(points[0]);
        let length = chord.length();
        if length <= MIN_CHORD {
            continue;
        }
        let unit = chord.scale(1.0 / length);
        let square = |v: Vec3| v.sub(unit.scale(v.dot(unit)));
        let down = square(GRAVITY);
        let n = if down.length() > 1e-6 {
            down.scale(1.0 / down.length())
        } else {
            // A vertical chord: sag the way the span already bulges, else any
            // square direction.
            let bulge = square(points[1].add(points[2]).scale(0.5).sub(points[0].add(points[3]).scale(0.5)));
            if bulge.length() > 1e-9 * length {
                bulge.scale(1.0 / bulge.length())
            } else {
                match unit.perpendicular() {
                    Ok(p) => p,
                    Err(_) => continue,
                }
            }
        };
        // Degree elevation 3 → 8: Qᵢ = Σⱼ C(3,j)·C(5,i−j)/C(8,i) · Pⱼ.
        let binomial = |n: usize, k: usize| -> f64 {
            (0..k).fold(1.0, |acc, i| acc * (n - i) as f64 / (i + 1) as f64)
        };
        let mut base = [Vec3::new(0.0, 0.0, 0.0); 9];
        for (i, slot) in base.iter_mut().enumerate() {
            for (j, point) in points.iter().enumerate() {
                if i >= j && i - j <= 5 {
                    let weight = binomial(3, j) * binomial(5, i - j) / binomial(8, i);
                    *slot = slot.add(point.scale(weight));
                }
            }
        }
        spans.push(Span {
            piece,
            base,
            lift: n.scale(128.0 / 35.0 * length),
        });
    }
    spans
}

/// A segment chain with every span of `spans` sagged by `alpha`.
fn shaped_chain(chain: &[NurbsCurve], spans: &[Span], alpha: f64) -> Option<Vec<NurbsCurve>> {
    let mut out = chain.to_vec();
    for span in spans {
        out[span.piece] = span.curve(alpha)?;
    }
    Some(out)
}

/// The smallest radius of curvature over a curve, sampled.
fn min_radius(curve: &NurbsCurve) -> f64 {
    let Ok([t0, t1]) = curve.domain() else { return f64::INFINITY };
    let mut smallest = f64::INFINITY;
    for i in 0..=CURVATURE_SAMPLES {
        let t = t0 + (t1 - t0) * i as f64 / CURVATURE_SAMPLES as f64;
        let Ok(d) = curve.derivatives(t, 2) else { continue };
        let (d1, d2) = (d[1], d[2]);
        let speed = d1.length();
        if speed <= 1e-12 {
            continue;
        }
        let bend = d1.cross(d2).length();
        if bend <= 1e-300 {
            continue;
        }
        smallest = smallest.min(speed * speed * speed / bend);
    }
    smallest
}

/// One segment as the length pass sees it.
pub(crate) struct HeldSegment<'a> {
    pub id: &'a str,
    pub chain: &'a mut Vec<NurbsCurve>,
    pub length: &'a mut f64,
    pub held_by: &'a mut Option<String>,
}

/// The pass: hold every connection with a set length, in block order, on the
/// segments of the network, and settle every route's length off the solved
/// curves. `diameters` gives each routed connection's wire diameter.
pub(crate) fn hold_lengths(
    connections: &[WireHarnessConnection],
    specs: &[LengthSpec],
    routes: &mut [RouteResult],
    segments: &mut [HeldSegment<'_>],
) {
    // Bundle radius per segment, from every routed wire on it (the bundle
    // that will be swept along the held shape).
    let bundle_radius = |segment: &str, routes: &[RouteResult]| -> f64 {
        let diameters: Vec<f64> = routes
            .iter()
            .filter(|route| route.feasible && route.segment_ids.iter().any(|s| s == segment))
            .filter_map(|route| connections.iter().find(|c| c.id == route.connection_id))
            .map(|c| c.diameter.max(MIN_DIAMETER))
            .collect();
        bundle_diameter(&diameters) * 0.5
    };

    for (index, connection) in connections.iter().enumerate() {
        let Some(spec) = specs.get(index) else { continue };
        let Some(set) = spec.set.clone() else { continue };
        let Some(route_index) = routes.iter().position(|r| r.connection_id == connection.id) else {
            continue;
        };
        if !routes[route_index].feasible {
            continue; // unrouted: its own status says why
        }
        let route_segments = routes[route_index].segment_ids.clone();
        let taut: f64 = route_segments
            .iter()
            .filter_map(|id| segments.iter().find(|s| s.id == id.as_str()))
            .map(|s| *s.length)
            .sum();
        routes[route_index].taut_length = Some(taut);
        let refuse = |route: &mut RouteResult, status: RouteStatus, message: String| {
            route.feasible = false;
            route.status = status;
            route.message = message;
        };
        let set = match set {
            Ok(value) if value > 0.0 => value,
            Ok(value) => {
                refuse(
                    &mut routes[route_index],
                    RouteStatus::LengthInvalid,
                    format!("the set length must be more than 0 (it is {})", fmt(value)),
                );
                continue;
            }
            Err(error) => {
                refuse(
                    &mut routes[route_index],
                    RouteStatus::LengthInvalid,
                    format!("the set length cannot be read: {error}"),
                );
                continue;
            }
        };
        routes[route_index].set_length = Some(set);
        routes[route_index].slack = Some(set - taut);
        let bend_floor = match spec.bend.clone() {
            None => 0.0,
            Some(Ok(value)) if value >= 0.0 => value,
            Some(Ok(value)) => {
                refuse(
                    &mut routes[route_index],
                    RouteStatus::LengthInvalid,
                    format!("the minimum bend radius must be 0 or more (it is {})", fmt(value)),
                );
                continue;
            }
            Some(Err(error)) => {
                refuse(
                    &mut routes[route_index],
                    RouteStatus::LengthInvalid,
                    format!("the minimum bend radius cannot be read: {error}"),
                );
                continue;
            }
        };
        let held_elsewhere: Vec<(String, String)> = route_segments
            .iter()
            .filter_map(|id| segments.iter().find(|s| s.id == id.as_str()))
            .filter_map(|s| s.held_by.clone().map(|by| (s.id.to_string(), by)))
            .collect();
        let held_note = || match held_elsewhere.first() {
            Some((segment, by)) => format!(" ({segment} is already held by wire {by})"),
            None => String::new(),
        };
        if taut > set + LENGTH_TOLERANCE {
            refuse(
                &mut routes[route_index],
                RouteStatus::LengthShort,
                format!(
                    "the route between its ends is {} mm long, {} mm more than the set length {} mm: the wire is {} mm short{}",
                    fmt(taut),
                    fmt(taut - set),
                    fmt(set),
                    fmt(taut - set),
                    held_note()
                ),
            );
            continue;
        }
        if set - taut <= LENGTH_TOLERANCE {
            continue; // met as drawn: nothing to shape
        }
        // The free segments on the route and their sag spans.
        let free: Vec<usize> = route_segments
            .iter()
            .filter_map(|id| segments.iter().position(|s| s.id == id.as_str()))
            .filter(|&i| segments[i].held_by.is_none())
            .collect();
        let spans: Vec<(usize, Vec<Span>)> = free
            .iter()
            .map(|&i| (i, spans_of(&segments[i].chain[..])))
            .filter(|(_, spans)| !spans.is_empty())
            .collect();
        if spans.is_empty() {
            let message = if held_elsewhere.is_empty() {
                format!(
                    "no spline on the route has a curved span to take up the {} mm of slack",
                    fmt(set - taut)
                )
            } else {
                format!(
                    "every spline on the route is already held by another wire{}, so the {} mm of slack has nowhere to go",
                    held_note(),
                    fmt(set - taut)
                )
            };
            refuse(&mut routes[route_index], RouteStatus::LengthConflict, message);
            continue;
        }
        let fixed: f64 = route_segments
            .iter()
            .filter_map(|id| segments.iter().position(|s| s.id == id.as_str()))
            .filter(|i| !spans.iter().any(|(j, _)| j == i))
            .map(|i| *segments[i].length)
            .sum();
        let total = |alpha: f64| -> Option<f64> {
            let mut sum = fixed;
            for (i, segment_spans) in &spans {
                sum += chain_length(&shaped_chain(&segments[*i].chain[..], segment_spans, alpha)?);
            }
            Some(sum)
        };
        let Some(alpha) = solve_alpha(set, &total) else {
            refuse(
                &mut routes[route_index],
                RouteStatus::LengthConflict,
                format!("the {} mm of slack could not be placed on the route's splines", fmt(set - taut)),
            );
            continue;
        };
        // The bend check, per shaped span.
        let mut tight: Option<(String, f64, f64)> = None;
        let mut solved: Vec<(usize, Vec<NurbsCurve>)> = Vec::new();
        for (i, segment_spans) in &spans {
            let Some(chain) = shaped_chain(&segments[*i].chain[..], segment_spans, alpha) else { continue };
            let required = bend_floor.max(bundle_radius(segments[*i].id, &*routes));
            for span in segment_spans {
                let drawn = min_radius(&segments[*i].chain[span.piece]);
                let shaped = min_radius(&chain[span.piece]);
                if shaped < required.min(drawn) * (1.0 - 1e-9)
                    && tight.as_ref().is_none_or(|(_, r, _)| shaped < *r)
                {
                    tight = Some((segments[*i].id.to_string(), shaped, required));
                }
            }
            solved.push((*i, chain));
        }
        if let Some((segment, radius, required)) = tight {
            refuse(
                &mut routes[route_index],
                RouteStatus::LengthBend,
                format!(
                    "taking up {} mm of slack bends {segment} to a radius of {} mm, tighter than the minimum bend radius {} mm: shorten the set length, or lengthen the route",
                    fmt(set - taut),
                    fmt(radius),
                    fmt(required)
                ),
            );
            continue;
        }
        for (i, chain) in solved {
            *segments[i].length = chain_length(&chain);
            *segments[i].chain = chain;
            *segments[i].held_by = Some(connection.id.clone());
        }
    }

    // Every routed wire that crosses a held segment is re-measured off the
    // solved curves (a free wire on no held segment keeps the router's own
    // sum, bit for bit).
    for route in routes.iter_mut() {
        let crosses_held = route.segment_ids.iter().any(|id| {
            segments.iter().any(|s| s.id == id.as_str() && s.held_by.is_some())
        });
        if !crosses_held {
            continue;
        }
        let measured: f64 = route
            .segment_ids
            .iter()
            .filter_map(|id| segments.iter().find(|s| s.id == id.as_str()))
            .map(|s| *s.length)
            .sum();
        if route.feasible {
            route.length = Some(measured);
        }
    }
}

/// Bisect `α ≥ 0` so `total(α) = target`; `total` is convex in `α` with
/// `total(0) ≤ target` and grows without bound.
fn solve_alpha(target: f64, total: &dyn Fn(f64) -> Option<f64>) -> Option<f64> {
    let mut lo = 0.0;
    let mut hi = 0.125;
    let mut guard = 0;
    while total(hi)? < target {
        lo = hi;
        hi *= 2.0;
        guard += 1;
        if guard > 60 {
            return None;
        }
    }
    for _ in 0..200 {
        let mid = 0.5 * (lo + hi);
        let value = total(mid)?;
        if (value - target).abs() <= LENGTH_TOLERANCE * 1e-3 {
            return Some(mid);
        }
        if value < target {
            lo = mid;
        } else {
            hi = mid;
        }
        if hi - lo <= f64::EPSILON * hi.max(1.0) {
            break;
        }
    }
    let mid = 0.5 * (lo + hi);
    ((total(mid)? - target).abs() <= LENGTH_TOLERANCE).then_some(mid)
}

/// Lengths in messages: up to three decimals, no trailing zeros.
fn fmt(value: f64) -> String {
    let text = format!("{value:.3}");
    let text = text.trim_end_matches('0').trim_end_matches('.');
    if text == "-0" { "0".into() } else { text.to_string() }
}

