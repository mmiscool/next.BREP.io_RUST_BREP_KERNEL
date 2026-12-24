//! Directed station control for a fitted intermittent fillet.
use super::MAX_SEGMENTS;
use crate::feature_pipeline::{Env, FeatureContext};
use serde_json::Value;

pub(super) const FIELDS: [&str; 5] = [
    "startStation", "startSetback", "endSetback", "farSidePhase", "noWeldWindows",
];

pub(super) fn is_authored(params: &Value) -> bool {
    FIELDS.iter().any(|key| authored(params.get(key)))
}

fn authored(value: Option<&Value>) -> bool {
    match value {
        None | Some(Value::Null) => false,
        Some(Value::String(text)) => !text.trim().is_empty(),
        Some(_) => true,
    }
}

pub(super) struct Layout {
    origin: f64,
    start_setback: f64,
    end_setback: f64,
    far_phase: f64,
    windows: Vec<(f64, f64)>,
}

impl Layout {
    pub(super) fn read(ctx: &FeatureContext, pitch: f64, both: bool, staggered: bool) -> Result<Self, String> {
        let number = |key, label| {
            if !authored(ctx.param(key)) {
                return Ok(None);
            }
            let value = ctx.number(key)?;
            if !value.is_finite() || value < 0.0 {
                return Err(format!("{label} must be finite and nonnegative"));
            }
            Ok(Some(value))
        };
        let start_setback = number("startSetback", "Start setback")?.unwrap_or_default();
        let end_setback = number("endSetback", "End setback")?.unwrap_or_default();
        let origin = number("startStation", "Start station")?.unwrap_or(start_setback);
        if origin < start_setback {
            return Err("Start station falls inside the start setback".into());
        }
        let phase = number("farSidePhase", "Far-side phase")?;
        if phase.is_some() && !both {
            return Err("Far-side phase requires Sides = BOTH".into());
        }
        let far_phase = phase.unwrap_or(if staggered { pitch * 0.5 } else { 0.0 });
        if far_phase >= pitch {
            return Err("Far-side phase must be less than one pitch".into());
        }
        let windows = parse_windows(ctx.param("noWeldWindows"), ctx.env)?;
        Ok(Self { origin, start_setback, end_setback, far_phase, windows })
    }

    pub(super) fn spans(&self, total: f64, segment: f64, pitch: f64, far: bool, tol: f64)
        -> Result<Vec<(f64, f64)>, String>
    {
        let side = if far { "far side" } else { "near side" };
        let end = total - self.end_setback;
        if end - self.start_setback <= tol {
            return Err(format!("{side}: start and end setbacks leave no usable seam"));
        }
        if segment <= tol {
            return Err(format!("{side}: segment length is within seam tolerance"));
        }
        let first = self.origin + if far { self.far_phase } else { 0.0 };
        // Offset the fit test by a floating-point allowance only. The geometric
        // trim tolerance below is larger and may exceed a legitimate pitch.
        let count = ((end - first - segment + 8.0 * f64::EPSILON * total) / pitch).floor() + 1.0;
        if count <= 0.0 {
            return Err(format!("{side}: no full segment fits between the start station and end setback"));
        }
        if count > MAX_SEGMENTS as f64 {
            return Err(format!("{side}: at most {MAX_SEGMENTS} intermittent segments (lengthen the pitch)"));
        }

        let mut windows = self.windows.clone();
        for (i, (start, stop)) in windows.iter().enumerate() {
            if *stop - *start <= tol {
                return Err(format!("{side}: no-weld window {} is within seam tolerance", i + 1));
            }
            // The near seam is the reference for authored windows. A shorter
            // far seam only intersects the portion of each window it reaches.
            if !far && *stop > total + 8.0 * f64::EPSILON * total {
                return Err(format!("no-weld window {} ends beyond the {total} long near seam", i + 1));
            }
        }
        windows.sort_by(|a, b| a.0.total_cmp(&b.0));
        let mut spans = Vec::new();
        let mut remaining = windows.as_slice();
        for i in 0..count as usize {
            let mut from = first + i as f64 * pitch;
            let to = (from + segment).min(end);
            while let Some((&(lo, hi), tail)) = remaining.split_first() {
                if lo >= to {
                    break;
                }
                if lo > from + tol {
                    spans.push((from, lo));
                }
                from = from.max(hi);
                if hi > to {
                    break;
                }
                remaining = tail;
            }
            if to > from + tol {
                spans.push((from, to));
            }
        }
        if spans.is_empty() {
            return Err(format!("{side}: no depositable segment remains after the no-weld windows"));
        }
        if spans.len() > MAX_SEGMENTS {
            return Err(format!("{side}: no-weld windows leave more than {MAX_SEGMENTS} stretches"));
        }
        Ok(spans)
    }
}

pub(in crate::feature_pipeline) fn parse_windows(value: Option<&Value>, env: &Env)
    -> Result<Vec<(f64, f64)>, String>
{
    if !authored(value) {
        return Ok(Vec::new());
    }
    let source = value.and_then(Value::as_str).ok_or("No-weld windows must be text in start..stop form")?;
    let mut windows = Vec::new();
    for (index, window) in source.trim().split(';').enumerate() {
        if index >= MAX_SEGMENTS {
            return Err(format!("Use at most {MAX_SEGMENTS} no-weld windows"));
        }
        let name = format!("no-weld window {}", index + 1);
        let (lo, hi) = window.split_once("..").ok_or_else(|| format!("{name}: enter start..stop"))?;
        let evaluate = |text: &str| env.eval(text.trim()).map_err(|error| format!("{name}: {error}"));
        let (lo, hi) = (evaluate(lo)?, evaluate(hi)?);
        if !lo.is_finite() || !hi.is_finite() || lo < 0.0 || lo >= hi {
            return Err(format!("{name}: require finite stations with 0 ≤ start < stop"));
        }
        windows.push((lo, hi));
    }
    Ok(windows)
}
