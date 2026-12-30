//! Runtime values of the language and their operators.

use std::fmt::Write;
use std::rc::Rc;

use super::ast::{BinOp, FunctionLiteral, UnOp};
use super::eval::Env;
use super::object::Object;
use super::print::expr_text;

#[derive(Clone, Debug)]
pub enum Value {
    Undef,
    Bool(bool),
    Num(f64),
    Str(Rc<str>),
    Vec(Rc<List>),
    Range(Range),
    Function(Rc<Closure>),
    /// A function read from an object, which its parameter `this` is given.
    Method(Rc<Closure>, Rc<Object>),
    Object(Rc<Object>),
}

/// A vector's elements and how deeply vectors nest inside it (a vector of
/// numbers is depth 1), so nesting can be bounded where vectors are built.
#[derive(Debug)]
pub struct List {
    items: Vec<Value>,
    pub depth: u32,
}

impl std::ops::Deref for List {
    type Target = Vec<Value>;
    fn deref(&self) -> &Vec<Value> {
        &self.items
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Range {
    pub begin: f64,
    pub step: f64,
    pub end: f64,
}

/// Largest number of values a range may produce.
pub const RANGE_MAX: u64 = 4_294_967_294;

impl Range {
    /// The number of values, or `Err` with the reason when the range is not
    /// iterable (an empty range is `Ok(0)`).
    pub fn count(&self) -> Result<u64, String> {
        let Range { begin, step, end } = *self;
        let too_many = || Err(format!("the range holds more than {RANGE_MAX} values"));
        if begin.is_nan() || step.is_nan() || end.is_nan() {
            return Ok(0);
        }
        if step == 0.0 {
            return if begin == end { Ok(0) } else { too_many() };
        }
        if begin == end {
            return Ok(1);
        }
        if (end > begin) != (step > 0.0) {
            return Ok(0);
        }
        if step.is_infinite() {
            return Ok(1);
        }
        if begin.is_infinite() || end.is_infinite() {
            return too_many();
        }
        let n = ((end - begin) / step).abs();
        // Fractional steps such as 1/3 land a hair short of the end.
        let n = (n * (1.0 + 4.0 * f64::EPSILON) + 1e-12).floor();
        if n >= RANGE_MAX as f64 {
            return Err(format!("the range holds more than {RANGE_MAX} values"));
        }
        Ok(n as u64 + 1)
    }

    pub fn at(&self, i: u64) -> f64 {
        if i == 0 {
            return self.begin;
        }
        self.begin + i as f64 * self.step
    }
}

/// A function value: its code and the environment it closes over.
pub struct Closure {
    pub literal: Rc<FunctionLiteral>,
    pub env: Env,
}

impl std::fmt::Debug for Closure {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "function")
    }
}

impl Value {
    pub fn num(&self) -> Option<f64> {
        match self {
            Value::Num(v) => Some(*v),
            _ => None,
        }
    }

    pub fn truthy(&self) -> bool {
        match self {
            Value::Undef => false,
            Value::Bool(b) => *b,
            Value::Num(v) => *v != 0.0,
            Value::Str(s) => !s.is_empty(),
            Value::Vec(v) => !v.is_empty(),
            Value::Object(o) => o.len() > 0,
            Value::Range(_) | Value::Function(_) | Value::Method(..) => true,
        }
    }

    pub fn type_name(&self) -> &'static str {
        match self {
            Value::Undef => "undefined",
            Value::Bool(_) => "bool",
            Value::Num(_) => "number",
            Value::Str(_) => "string",
            Value::Vec(_) => "vector",
            Value::Range(_) => "range",
            Value::Function(_) | Value::Method(..) => "function",
            Value::Object(_) => "object",
        }
    }

    pub fn vec(items: Vec<Value>) -> Value {
        let depth = 1 + items.iter().map(Value::depth).max().unwrap_or(0);
        Value::Vec(Rc::new(List { items, depth }))
    }

    /// How deeply vectors and objects nest in this value (0 for any other).
    pub fn depth(&self) -> u32 {
        match self {
            Value::Vec(l) => l.depth,
            Value::Object(o) => o.depth,
            _ => 0,
        }
    }

    pub fn str(s: &str) -> Value {
        Value::Str(s.into())
    }

    /// The numbers of a vector of numbers.
    pub fn numbers(&self) -> Option<Vec<f64>> {
        match self {
            Value::Vec(v) => v.iter().map(Value::num).collect(),
            _ => None,
        }
    }

    /// Text as `echo` prints it: strings quoted.
    pub fn echo_text(&self) -> String {
        let mut s = String::new();
        self.write(&mut s, true);
        s
    }

    /// Text as `str` makes it: a top-level string unquoted.
    pub fn str_text(&self) -> String {
        match self {
            Value::Str(s) => s.to_string(),
            other => other.echo_text(),
        }
    }

    fn write(&self, out: &mut String, quote: bool) {
        match self {
            Value::Undef => out.push_str("undef"),
            Value::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
            Value::Num(v) => out.push_str(&format_number(*v)),
            Value::Str(s) => {
                if quote {
                    out.push('"');
                    out.push_str(s);
                    out.push('"');
                } else {
                    out.push_str(s);
                }
            }
            Value::Vec(items) => {
                out.push('[');
                for (i, item) in items.iter().enumerate() {
                    if i > 0 {
                        out.push_str(", ");
                    }
                    item.write(out, true);
                }
                out.push(']');
            }
            Value::Range(r) => {
                let _ = write!(out, "[{} : {} : {}]", format_number(r.begin), format_number(r.step), format_number(r.end));
            }
            Value::Object(o) => o.write(out),
            Value::Function(f) | Value::Method(f, _) => {
                out.push_str("function(");
                for (i, p) in f.literal.params.iter().enumerate() {
                    if i > 0 {
                        out.push_str(", ");
                    }
                    out.push_str(&p.name);
                    if let Some(d) = &p.default {
                        out.push_str(" = ");
                        out.push_str(&expr_text(d));
                    }
                }
                out.push_str(") ");
                out.push_str(&expr_text(&f.literal.body));
            }
        }
    }
}

/// Six significant digits, trailing zeros trimmed; positional notation for
/// decimal exponents -5 to 5, otherwise `m e±x` with no exponent padding.
pub fn format_number(v: f64) -> String {
    if v.is_nan() {
        return "nan".into();
    }
    if v.is_infinite() {
        return if v > 0.0 { "inf".into() } else { "-inf".into() };
    }
    if v == 0.0 {
        return "0".into();
    }
    let sci = format!("{v:.5e}");
    let (mantissa, exponent) = sci.split_once('e').unwrap_or((&sci, "0"));
    let exponent: i32 = exponent.parse().unwrap_or(0);
    if (-5..6).contains(&exponent) {
        let decimals = (5 - exponent).max(0) as usize;
        let fixed = format!("{v:.decimals$}");
        trim_zeros(&fixed)
    } else {
        let m = trim_zeros(mantissa);
        format!("{m}e{}{}", if exponent < 0 { "-" } else { "+" }, exponent.abs())
    }
}

fn trim_zeros(s: &str) -> String {
    if s.contains('.') {
        s.trim_end_matches('0').trim_end_matches('.').to_string()
    } else {
        s.to_string()
    }
}

/// Deep equality as `==` defines it.
pub fn equal(a: &Value, b: &Value) -> bool {
    match (a, b) {
        (Value::Undef, Value::Undef) => true,
        (Value::Bool(x), Value::Bool(y)) => x == y,
        (Value::Num(x), Value::Num(y)) => x == y,
        (Value::Str(x), Value::Str(y)) => x == y,
        (Value::Vec(x), Value::Vec(y)) => x.len() == y.len() && x.iter().zip(y.iter()).all(|(p, q)| equal(p, q)),
        // Two empty ranges are the same (empty) sequence.
        (Value::Range(x), Value::Range(y)) => x == y || (x.count() == Ok(0) && y.count() == Ok(0)),
        (Value::Function(x), Value::Function(y)) => Rc::ptr_eq(x, y),
        (Value::Method(x, a), Value::Method(y, b)) => Rc::ptr_eq(x, y) && Rc::ptr_eq(a, b),
        (Value::Object(x), Value::Object(y)) => x.equals(y),
        _ => false,
    }
}

/// The result of a binary operator, or `Err(())` when it is undefined for
/// these operand types (the caller warns and yields undef).
pub fn binary(op: BinOp, a: &Value, b: &Value) -> Result<Value, String> {
    use Value::*;
    let undefined = || Err(format!("{} {} {} is not defined", a.type_name(), op.symbol(), b.type_name()));
    match op {
        BinOp::Eq => Ok(Bool(equal(a, b))),
        BinOp::Ne => Ok(Bool(!equal(a, b))),
        BinOp::Lt | BinOp::Le | BinOp::Gt | BinOp::Ge => {
            let ord = match (a, b) {
                (Num(x), Num(y)) => x.partial_cmp(y),
                (Str(x), Str(y)) => Some(x.cmp(y)),
                (Bool(x), Bool(y)) => Some(x.cmp(y)),
                (Vec(_), Vec(_)) => compare_vectors(a, b),
                (Range(x), Range(y)) => compare_ranges(x, y),
                _ => return undefined(),
            };
            let Some(ord) = ord else { return Ok(Bool(false)) };
            use std::cmp::Ordering::*;
            Ok(Bool(match op {
                BinOp::Lt => ord == Less,
                BinOp::Le => ord != Greater,
                BinOp::Gt => ord == Greater,
                _ => ord != Less,
            }))
        }
        BinOp::BitOr | BinOp::BitAnd | BinOp::Shl | BinOp::Shr => {
            let (Num(x), Num(y)) = (a, b) else { return undefined() };
            let (x, y) = (to_i64(*x), to_i64(*y));
            match op {
                BinOp::BitOr => Ok(Num((x | y) as f64)),
                BinOp::BitAnd => Ok(Num((x & y) as f64)),
                _ => {
                    if y < 0 {
                        return Err("a shift by a negative count".into());
                    }
                    if y >= 64 {
                        return Err("a shift by 64 or more".into());
                    }
                    Ok(Num(if op == BinOp::Shl { x.wrapping_shl(y as u32) } else { x >> y } as f64))
                }
            }
        }
        BinOp::Add | BinOp::Sub => match (a, b) {
            (Num(x), Num(y)) => Ok(Num(if op == BinOp::Add { x + y } else { x - y })),
            (Vec(x), Vec(y)) => {
                let n = x.len().min(y.len());
                let mut out = std::vec::Vec::with_capacity(n);
                for i in 0..n {
                    match binary(op, &x[i], &y[i]) {
                        Ok(v) => out.push(v),
                        Err(_) => return Ok(Undef),
                    }
                }
                Ok(Value::vec(out))
            }
            _ => undefined(),
        },
        BinOp::Mul => match (a, b) {
            (Num(x), Num(y)) => Ok(Num(x * y)),
            (Num(_), Vec(v)) => Ok(scale_vector(v, a, true)),
            (Vec(v), Num(_)) => Ok(scale_vector(v, b, false)),
            (Vec(x), Vec(y)) => Ok(multiply_vectors(x, y)),
            _ => undefined(),
        },
        BinOp::Div => match (a, b) {
            (Num(x), Num(y)) => Ok(Num(x / y)),
            (Vec(v), Num(_)) => Ok(Value::vec(
                v.iter().map(|e| binary(BinOp::Div, e, b).unwrap_or(Undef)).collect(),
            )),
            (Num(_), Vec(v)) => Ok(Value::vec(
                v.iter().map(|e| binary(BinOp::Div, a, e).unwrap_or(Undef)).collect(),
            )),
            _ => undefined(),
        },
        BinOp::Mod => match (a, b) {
            (Num(x), Num(y)) => Ok(Num(x % y)),
            _ => undefined(),
        },
        BinOp::Pow => match (a, b) {
            (Num(x), Num(y)) => Ok(Num(x.powf(*y))),
            _ => undefined(),
        },
        BinOp::Or | BinOp::And => unreachable!("short-circuit operators are evaluated by the caller"),
    }
}

fn compare_vectors(a: &Value, b: &Value) -> Option<std::cmp::Ordering> {
    let (Value::Vec(x), Value::Vec(y)) = (a, b) else { return None };
    for (p, q) in x.iter().zip(y.iter()) {
        let ord = match (p, q) {
            (Value::Num(m), Value::Num(n)) => m.partial_cmp(n)?,
            (Value::Str(m), Value::Str(n)) => m.cmp(n),
            (Value::Vec(_), Value::Vec(_)) => compare_vectors(p, q)?,
            _ => return None,
        };
        if ord != std::cmp::Ordering::Equal {
            return Some(ord);
        }
    }
    Some(x.len().cmp(&y.len()))
}

/// Ranges order as the sequences of values they hold. Two arithmetic
/// sequences that agree in their first two values agree throughout, so the
/// first two values and then the counts decide.
fn compare_ranges(x: &Range, y: &Range) -> Option<std::cmp::Ordering> {
    let (n, m) = (x.count().ok()?, y.count().ok()?);
    for i in 0..n.min(m).min(2) {
        match x.at(i).partial_cmp(&y.at(i))? {
            std::cmp::Ordering::Equal => {}
            other => return Some(other),
        }
    }
    Some(n.cmp(&m))
}

fn to_i64(v: f64) -> i64 {
    if v >= 9.223372036854776e18 {
        // Values past i64 wrap through u64 so 0xffff... keeps its bits.
        (v as u64) as i64
    } else {
        v as i64
    }
}

fn scale_vector(v: &[Value], k: &Value, k_first: bool) -> Value {
    Value::vec(
        v.iter()
            .map(|e| {
                let r = if k_first { binary(BinOp::Mul, k, e) } else { binary(BinOp::Mul, e, k) };
                r.unwrap_or(Value::Undef)
            })
            .collect(),
    )
}

/// Vector times vector: a dot product, a matrix-vector, vector-matrix or
/// matrix-matrix product, by the operands' shapes.
fn multiply_vectors(x: &[Value], y: &[Value]) -> Value {
    let all_num = |v: &[Value]| v.iter().all(|e| matches!(e, Value::Num(_)));
    let rows = |v: &[Value]| -> Option<Vec<Vec<f64>>> {
        v.iter().map(|r| r.numbers()).collect()
    };
    if all_num(x) && all_num(y) {
        if x.len() != y.len() || x.is_empty() {
            return Value::Undef;
        }
        return Value::Num(x.iter().zip(y).map(|(a, b)| a.num().unwrap() * b.num().unwrap()).sum());
    }
    if all_num(y) {
        // matrix * vector
        let Some(m) = rows(x) else { return Value::Undef };
        if m.iter().any(|r| r.len() != y.len()) {
            return Value::Undef;
        }
        let v: Vec<f64> = y.iter().map(|e| e.num().unwrap()).collect();
        return Value::vec(m.iter().map(|r| Value::Num(r.iter().zip(&v).map(|(a, b)| a * b).sum())).collect());
    }
    let Some(b) = rows(y) else { return Value::Undef };
    let cols = b.first().map_or(0, |r| r.len());
    if b.iter().any(|r| r.len() != cols) {
        return Value::Undef;
    }
    if all_num(x) {
        // vector * matrix
        if x.len() != b.len() {
            return Value::Undef;
        }
        let v: Vec<f64> = x.iter().map(|e| e.num().unwrap()).collect();
        return Value::vec((0..cols).map(|j| Value::Num((0..b.len()).map(|i| v[i] * b[i][j]).sum())).collect());
    }
    let Some(a) = rows(x) else { return Value::Undef };
    if a.iter().any(|r| r.len() != b.len()) {
        return Value::Undef;
    }
    Value::vec(
        a.iter()
            .map(|r| Value::vec((0..cols).map(|j| Value::Num((0..b.len()).map(|i| r[i] * b[i][j]).sum())).collect()))
            .collect(),
    )
}

pub fn unary(op: UnOp, a: &Value) -> Result<Value, String> {
    match (op, a) {
        (UnOp::Not, v) => Ok(Value::Bool(!v.truthy())),
        (UnOp::Neg, Value::Num(x)) => Ok(Value::Num(-x)),
        (UnOp::Plus, Value::Num(x)) => Ok(Value::Num(*x)),
        (UnOp::Neg, Value::Vec(v)) => Ok(Value::vec(v.iter().map(|e| unary(UnOp::Neg, e).unwrap_or(Value::Undef)).collect())),
        (UnOp::Plus, Value::Vec(_)) => Ok(a.clone()),
        (UnOp::BitNot, Value::Num(x)) => Ok(Value::Num(!to_i64(*x) as f64)),
        (op, v) => {
            let sym = match op {
                UnOp::Neg => "-",
                UnOp::Plus => "+",
                UnOp::BitNot => "~",
                UnOp::Not => "!",
            };
            Err(format!("{sym} is not defined for a {}", v.type_name()))
        }
    }
}
