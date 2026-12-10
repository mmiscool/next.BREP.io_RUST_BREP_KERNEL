//! Point coordinates written as expressions (`"x": "body_x/2"`).
//!
//! The SKETCH feature evaluates a string coordinate against the document's
//! expressions before it solves (`feature_pipeline/features/sketch/frame.rs`), so a
//! sketch may place its points by expression. The editor's [`SketchDoc`] holds
//! numbers, so an expression sketch is opened by evaluating each such coordinate
//! once ([`take_point_expressions`]) and keeping the expression beside the
//! session. Finish writes the expression back ([`restore_point_expressions`]) for
//! every coordinate that still has the value it evaluated to, so opening and
//! finishing a sketch never turns an expression into a number. A coordinate the
//! edit moved keeps the number it was moved to: the edit replaced it.
//!
//! A constraint whose `value` is an expression string is opened the way the
//! editor writes a typed expression: `valueExpr` holds the text and `value` the
//! number.
//!
//! Kernel-free: the caller passes the evaluator.
//!
//! [`SketchDoc`]: super::SketchDoc

use std::collections::BTreeMap;

use serde_json::Value;

use super::doc::id_key;

/// One point's coordinate expressions, each with the value it evaluated to.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PointExpr {
    pub x: Option<(String, f64)>,
    pub y: Option<(String, f64)>,
}

impl PointExpr {
    /// The expression and value of axis `0` (x) or `1` (y).
    pub fn axis(&self, axis: usize) -> Option<&(String, f64)> {
        if axis == 0 { self.x.as_ref() } else { self.y.as_ref() }
    }

    fn axis_mut(&mut self, axis: usize) -> &mut Option<(String, f64)> {
        if axis == 0 { &mut self.x } else { &mut self.y }
    }

    pub fn is_empty(&self) -> bool {
        self.x.is_none() && self.y.is_none()
    }
}

/// The expression coordinates of a sketch, keyed by point id ([`id_key`]).
#[derive(Clone, Debug, Default, PartialEq)]
pub struct PointExprs {
    points: BTreeMap<String, PointExpr>,
}

impl PointExprs {
    pub fn is_empty(&self) -> bool {
        self.points.is_empty()
    }

    pub fn get(&self, id: &Value) -> Option<&PointExpr> {
        self.points.get(&id_key(id))
    }

    /// Set (`Some`) or clear (`None`, a plain number) one axis of a point.
    pub fn set(&mut self, id: &Value, axis: usize, expr: Option<(String, f64)>) {
        let key = id_key(id);
        let entry = self.points.entry(key.clone()).or_default();
        *entry.axis_mut(axis) = expr;
        if entry.is_empty() {
            self.points.remove(&key);
        }
    }
}

/// A coordinate still has the value its expression evaluated to.
fn unchanged(current: f64, evaluated: f64) -> bool {
    (current - evaluated).abs() <= 1e-9 * current.abs().max(evaluated.abs()).max(1.0)
}

/// Replace every expression coordinate (and expression constraint `value`) in the
/// raw `sketch` JSON by its number, returning the expressions taken. An expression
/// that does not evaluate is an error naming the point and the text, and leaves
/// the sketch unchanged in meaning (the caller does not open it).
pub fn take_point_expressions(
    sketch: &mut Value,
    eval: impl Fn(&str) -> Result<f64, String>,
) -> Result<PointExprs, String> {
    let mut out = PointExprs::default();
    if let Some(points) = sketch.get_mut("points").and_then(Value::as_array_mut) {
        for point in points {
            let id = point.get("id").cloned().unwrap_or(Value::Null);
            for (axis, key) in ["x", "y"].into_iter().enumerate() {
                let Some(Value::String(text)) = point.get(key) else { continue };
                let text = text.trim().to_string();
                let number = if text.is_empty() {
                    0.0
                } else {
                    eval(&text)
                        .map_err(|error| format!("point {} {key} = `{text}`: {error}", id_key(&id)))?
                };
                if !number.is_finite() {
                    return Err(format!("point {} {key} = `{text}` evaluated to {number}", id_key(&id)));
                }
                point[key] = Value::from(number);
                if !text.is_empty() {
                    out.set(&id, axis, Some((text, number)));
                }
            }
        }
    }
    if let Some(constraints) = sketch.get_mut("constraints").and_then(Value::as_array_mut) {
        for constraint in constraints {
            let Some(Value::String(text)) = constraint.get("value") else { continue };
            let text = text.trim().to_string();
            let id = constraint.get("id").map(id_key).unwrap_or_default();
            let number = eval(&text).map_err(|error| format!("constraint {id} value = `{text}`: {error}"))?;
            constraint["value"] = Value::from(number);
            let has_expr = constraint.get("valueExpr").and_then(Value::as_str).is_some_and(|s| !s.trim().is_empty());
            if !has_expr {
                constraint["valueExpr"] = Value::String(text);
            }
        }
    }
    Ok(out)
}

/// Write each kept expression back into the raw `sketch` JSON (Finish), for every
/// point that still exists with the value its expression had.
pub fn restore_point_expressions(sketch: &mut Value, exprs: &PointExprs) {
    if exprs.is_empty() {
        return;
    }
    let Some(points) = sketch.get_mut("points").and_then(Value::as_array_mut) else { return };
    for point in points {
        let Some(expr) = point.get("id").and_then(|id| exprs.get(id)).cloned() else { continue };
        for (axis, key) in ["x", "y"].into_iter().enumerate() {
            let Some((text, evaluated)) = expr.axis(axis) else { continue };
            if point.get(key).and_then(Value::as_f64).is_some_and(|current| unchanged(current, *evaluated)) {
                point[key] = Value::String(text.clone());
            }
        }
    }
}

