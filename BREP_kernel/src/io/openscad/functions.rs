//! Built-in functions. Trigonometry works in degrees, and the angles whose
//! sines are exact (multiples of 30 and 45 degrees) give exact values, with
//! the odd/even symmetry and the 360-degree period held exactly.

use super::ast::Pos;
use super::eval::{EResult, Evaluator};
use super::object;
use super::random::{seed, MersenneTwister};
use super::value::{equal, Value};

type Args = [(Option<String>, Value)];

/// `dxf_dim(file, layer, origin, scale, name)` and `dxf_cross(file, layer,
/// origin, scale)`: a dimension's measure, or the point where two lines of a
/// DXF drawing meet; undef, with a warning, where the file has none. A file
/// that OpenSCAD may read and this importer cannot is recorded, so that a
/// solid built after the call is refused rather than built on undef.
fn dxf_value(ev: &mut Evaluator, function: &str, args: &Args, pos: Pos) -> Value {
    const NAMES: [&str; 5] = ["file", "layer", "origin", "scale", "name"];
    let mut given: [&Value; 5] = [&Value::Undef; 5];
    let mut next = 0;
    for (name, value) in args {
        let slot = match name {
            Some(name) => NAMES.iter().position(|n| n == name),
            None => {
                next += 1;
                Some(next - 1)
            }
        };
        if let Some(place) = slot.and_then(|k| given.get_mut(k)) {
            *place = value;
        }
    }
    let [file, layer, origin, scale, name] = given;
    let word = |v: &Value| if matches!(v, Value::Undef) { String::new() } else { v.str_text() };
    let Value::Str(path) = file else {
        ev.warn(pos, format!("{function}() names no DXF file; it is undef"));
        return Value::Undef;
    };
    let at = match (origin, origin.numbers().as_deref()) {
        (_, Some(&[x, y])) => [x, y],
        (Value::Undef, _) => [0.0, 0.0],
        _ => {
            ev.warn(pos, format!("{function}(): the origin is not two numbers; it is [0, 0]"));
            [0.0, 0.0]
        }
    };
    let placement = super::dxf::DrawingPlacement { layer: Some(word(layer)).filter(|l| !l.is_empty()), origin: at, scale: scale.num().unwrap_or(1.0) };
    let Some((_, data)) = ev.load_data(path, pos) else { return Value::Undef };
    let text = String::from_utf8_lossy(&data);
    let read = if function == "dxf_dim" {
        let name = word(name);
        super::dxf::dxf_dimension(&text, &name, &placement)
            .map(|d| d.map(Value::Num).map_err(|why| format!("the dimension '{name}' {why}")))
            .ok_or_else(|| "it is not a DXF drawing that can be read".to_string())
    } else {
        super::dxf::dxf_cross(&text, &placement).map(|p| p.map(|p| Value::vec(p.map(Value::Num).to_vec())).ok_or_else(|| "no two lines stand alone and cross".to_string()))
    };
    match read {
        Ok(Ok(value)) => value,
        Ok(Err(why)) => {
            ev.warn(pos, format!("{function}() of '{path}': {why}; it is undef"));
            Value::Undef
        }
        Err(why) => {
            ev.unread_value(pos, format!("{function}() of '{path}': {why}; it reads as undef"));
            Value::Undef
        }
    }
}

/// Calls built-in `name`, or `None` when there is no such built-in.
pub fn call(ev: &mut Evaluator, name: &str, args: &Args, pos: Pos) -> EResult<Option<Value>> {
    let positional: Vec<&Value> = args.iter().map(|(_, v)| v).collect();
    let n = |i: usize| positional.get(i).and_then(|v| v.num());
    let one = |f: fn(f64) -> f64| -> Value {
        match positional.first() {
            Some(Value::Num(x)) if positional.len() == 1 => Value::Num(f(*x)),
            _ => Value::Undef,
        }
    };
    let v = match name {
        "dxf_dim" | "dxf_cross" => dxf_value(ev, name, args, pos),
        "textmetrics" | "fontmetrics" => super::modules::measured(ev, name, args, pos),
        "object" => {
            let made = object::object(ev, args, pos);
            ev.nested(made)?
        }
        "has_key" => match positional[..] {
            [Value::Object(o), Value::Str(key)] => Value::Bool(o.has(key)),
            _ => {
                ev.warn(pos, "has_key() takes an object and a name");
                Value::Undef
            }
        },
        "abs" => one(f64::abs),
        "sign" => one(|x| if x > 0.0 { 1.0 } else if x < 0.0 { -1.0 } else { 0.0 }),
        "sin" => one(sin_deg),
        "cos" => one(cos_deg),
        "tan" => one(tan_deg),
        "asin" => one(|x| whole_degree(x.asin().to_degrees(), |d| sin_deg(d) == x)),
        "acos" => one(|x| whole_degree(x.acos().to_degrees(), |d| cos_deg(d) == x)),
        "atan" => one(|x| whole_degree(x.atan().to_degrees(), |d| tan_deg(d) == x)),
        "atan2" => match (n(0), n(1)) {
            (Some(y), Some(x)) if positional.len() == 2 => Value::Num(whole_degree(y.atan2(x).to_degrees(), |d| {
                let (s, c) = (sin_deg(d), cos_deg(d));
                y * c == x * s && y * s >= 0.0 && x * c >= 0.0
            })),
            _ => Value::Undef,
        },
        "floor" => one(f64::floor),
        "ceil" => one(f64::ceil),
        "round" => one(f64::round),
        "sqrt" => one(f64::sqrt),
        "exp" => one(f64::exp),
        "ln" => one(f64::ln),
        "log" => match (n(0), n(1)) {
            (Some(b), Some(x)) if positional.len() == 2 => Value::Num(x.ln() / b.ln()),
            (Some(x), None) if positional.len() == 1 => Value::Num(x.log10()),
            _ => Value::Undef,
        },
        "pow" => match (n(0), n(1)) {
            (Some(a), Some(b)) if positional.len() == 2 => Value::Num(a.powf(b)),
            _ => Value::Undef,
        },
        "min" | "max" => min_max(name == "max", &positional),
        "norm" if positional.len() != 1 => Value::Undef,
        "norm" => match positional.first().and_then(|v| v.numbers()) {
            Some(v) => Value::Num(v.iter().map(|x| x * x).sum::<f64>().sqrt()),
            None => Value::Undef,
        },
        "cross" if positional.len() != 2 => Value::Undef,
        "cross" => cross(&positional),
        "len" if positional.len() != 1 => Value::Undef,
        "len" => match positional.first() {
            Some(Value::Vec(v)) => Value::Num(v.len() as f64),
            Some(Value::Str(s)) => Value::Num(s.chars().count() as f64),
            Some(Value::Object(o)) => Value::Num(o.len() as f64),
            Some(other) => {
                ev.warn(pos, format!("len() takes a string or a vector, not a {}", other.type_name()));
                Value::Undef
            }
            None => Value::Undef,
        },
        "concat" => {
            let mut out = Vec::new();
            for v in &positional {
                match v {
                    Value::Vec(items) => out.extend(items.iter().cloned()),
                    other => out.push((*other).clone()),
                }
            }
            Value::vec(out)
        }
        "lookup" if positional.len() != 2 => Value::Undef,
        "lookup" => lookup(&positional),
        "str" => Value::str(&positional.iter().map(|v| v.str_text()).collect::<String>()),
        "chr" => {
            let mut s = String::new();
            for v in &positional {
                chr_into(v, &mut s);
            }
            Value::str(&s)
        }
        "ord" if positional.len() != 1 => Value::Undef,
        "ord" => match positional.first() {
            Some(Value::Str(s)) if !s.is_empty() => Value::Num(s.chars().next().unwrap() as u32 as f64),
            _ => Value::Undef,
        },
        "search" => search(ev, pos, &positional),
        "version_num" if !positional.is_empty() => Value::Undef,
        "version" => Value::vec(vec![Value::Num(2021.0), Value::Num(1.0), Value::Num(0.0)]),
        "version_num" => Value::Num(20210100.0),
        "is_undef" | "is_bool" | "is_num" | "is_string" | "is_list" | "is_function" | "is_object" if positional.len() != 1 => {
            ev.warn(pos, format!("{name}() takes one argument"));
            Value::Undef
        }
        "is_undef" => Value::Bool(matches!(positional[0], Value::Undef)),
        "is_bool" => Value::Bool(matches!(positional[0], Value::Bool(_))),
        "is_num" => Value::Bool(matches!(positional[0], Value::Num(x) if !x.is_nan())),
        "is_string" => Value::Bool(matches!(positional[0], Value::Str(_))),
        "is_list" => Value::Bool(matches!(positional[0], Value::Vec(_))),
        "is_function" => Value::Bool(matches!(positional[0], Value::Function(_) | Value::Method(..))),
        "is_object" => Value::Bool(matches!(positional[0], Value::Object(_))),
        "rands" => rands(ev, pos, &positional),
        _ => return Ok(None),
    };
    Ok(Some(v))
}

/// An inverse's angle, made the whole degree next to it when that degree's
/// exact forward value reproduces the argument, so `asin(sin(a)) == a` for
/// whole `a`.
fn whole_degree(d: f64, reproduces: impl Fn(f64) -> bool) -> f64 {
    let n = d.round();
    if n != d && (n - d).abs() < 1e-6 && reproduces(n) {
        n
    } else {
        d
    }
}

const SQRT3: f64 = 1.7320508075688772;
const SQRT2: f64 = std::f64::consts::SQRT_2;

/// Sine of an angle in [0, 90] degrees: exact at 0, 30, 45, 60, 90.
fn sin_quadrant(r: f64) -> f64 {
    match r {
        0.0 => 0.0,
        30.0 => 0.5,
        45.0 => SQRT2 / 2.0,
        60.0 => SQRT3 / 2.0,
        90.0 => 1.0,
        r if r <= 45.0 => r.to_radians().sin(),
        r => (90.0 - r).to_radians().cos(),
    }
}

pub fn sin_deg(x: f64) -> f64 {
    if !x.is_finite() {
        return f64::NAN;
    }
    if x < 0.0 {
        return -sin_deg(-x);
    }
    let mut r = x % 360.0;
    let mut sign = 1.0;
    if r >= 180.0 {
        r -= 180.0;
        sign = -1.0;
    }
    if r > 90.0 {
        r = 180.0 - r;
    }
    let s = sign * sin_quadrant(r);
    // sin(180) is +0, so that sin(-180) is -0.
    if s == 0.0 { 0.0 } else { s }
}

pub fn cos_deg(x: f64) -> f64 {
    if !x.is_finite() {
        return f64::NAN;
    }
    let mut r = x.abs() % 360.0;
    if r > 180.0 {
        r = 360.0 - r;
    }
    if r > 90.0 {
        -sin_quadrant(r - 90.0)
    } else {
        sin_quadrant(90.0 - r)
    }
}

fn tan_quadrant(r: f64) -> f64 {
    match r {
        0.0 => 0.0,
        30.0 => SQRT3 / 3.0,
        45.0 => 1.0,
        60.0 => SQRT3,
        r => r.to_radians().tan(),
    }
}

pub fn tan_deg(x: f64) -> f64 {
    if !x.is_finite() {
        return f64::NAN;
    }
    let r = x.rem_euclid(360.0);
    if r < 90.0 {
        tan_quadrant(r)
    } else if r == 90.0 {
        f64::INFINITY
    } else if r <= 180.0 {
        -tan_quadrant(180.0 - r)
    } else if r < 270.0 {
        tan_quadrant(r - 180.0)
    } else if r == 270.0 {
        f64::NEG_INFINITY
    } else {
        -tan_quadrant(360.0 - r)
    }
}

fn min_max(max: bool, args: &[&Value]) -> Value {
    // The first stays until another is past it, which nothing is of a NaN.
    let pick = |a: f64, b: f64| if (max && b > a) || (!max && b < a) { b } else { a };
    let nums: Option<Vec<f64>> = if args.len() == 1 {
        match args[0] {
            Value::Vec(v) => v.iter().map(Value::num).collect(),
            Value::Num(x) => Some(vec![*x]),
            _ => None,
        }
    } else {
        args.iter().map(|v| v.num()).collect()
    };
    match nums {
        Some(v) if !v.is_empty() => Value::Num(v[1..].iter().fold(v[0], |a, &b| pick(a, b))),
        _ => Value::Undef,
    }
}

fn cross(args: &[&Value]) -> Value {
    let (Some(Value::Vec(a)), Some(Value::Vec(b))) = (args.first(), args.get(1)) else { return Value::Undef };
    if a.len() == 2 && b.len() == 2 {
        // In the plane what is no number counts as 0.
        let n = |v: &Value| v.num().unwrap_or(0.0);
        return Value::Num(n(&a[0]) * n(&b[1]) - n(&a[1]) * n(&b[0]));
    }
    let numbers = |v: &[Value]| -> Option<Vec<f64>> { v.iter().map(|x| x.num().filter(|x| x.is_finite())).collect() };
    match (numbers(a), numbers(b)) {
        (Some(a), Some(b)) if a.len() == 3 && b.len() == 3 => Value::vec(vec![
            Value::Num(a[1] * b[2] - a[2] * b[1]),
            Value::Num(a[2] * b[0] - a[0] * b[2]),
            Value::Num(a[0] * b[1] - a[1] * b[0]),
        ]),
        _ => Value::Undef,
    }
}

/// `lookup(key, table)`: rows of exactly two numbers count, the others are
/// passed over, but the first has to be one. Of rows with one key the first
/// found holds.
fn lookup(args: &[&Value]) -> Value {
    let (Some(Value::Num(key)), Some(Value::Vec(table))) = (args.first(), args.get(1)) else {
        return Value::Undef;
    };
    let row = |r: &Value| match r {
        Value::Vec(p) if p.len() == 2 => Some((p[0].num()?, p[1].num()?)),
        _ => None,
    };
    let Some(first) = table.first().and_then(row).filter(|_| key.is_finite()) else { return Value::Undef };
    let (mut below, mut above) = (first, first);
    for r in table.iter().skip(1).filter_map(row) {
        if r.0 <= *key && (r.0 > below.0 || below.0 > *key) {
            below = r;
        }
        if r.0 >= *key && (r.0 < above.0 || above.0 < *key) {
            above = r;
        }
    }
    if *key <= below.0 {
        return Value::Num(above.1);
    }
    if *key >= above.0 {
        return Value::Num(below.1);
    }
    let t = (key - below.0) / (above.0 - below.0);
    Value::Num(above.1 * t + below.1 * (1.0 - t))
}

fn chr_into(v: &Value, s: &mut String) {
    match v {
        Value::Num(x) => {
            if *x >= 1.0 {
                if let Some(c) = char::from_u32(*x as u32) {
                    s.push(c);
                }
            }
        }
        Value::Vec(items) => {
            for i in items.iter() {
                chr_into(i, s);
            }
        }
        Value::Range(r) => {
            for i in 0..r.count().unwrap_or(0) {
                chr_into(&Value::Num(r.at(i)), s);
            }
        }
        _ => {}
    }
}

/// `search(match, in, num_returns = 1, column = 0)`.
fn search(ev: &mut Evaluator, pos: Pos, args: &[&Value]) -> Value {
    let (Some(needle), Some(hay)) = (args.first(), args.get(1)) else { return Value::Undef };
    let num_returns = args.get(2).map_or(1.0, |v| v.num().unwrap_or(0.0)).max(0.0) as usize;
    let column = args.get(3).and_then(|v| v.num()).unwrap_or(0.0).max(0.0) as usize;
    let items: Vec<Value> = match hay {
        Value::Vec(v) => v.iter().cloned().collect(),
        Value::Str(s) => s.chars().map(|c| Value::Str(c.to_string().into())).collect(),
        _ => Vec::new(),
    };
    // A vector target matches a whole row; anything else the row's column.
    let key_of = |item: &Value, target: &Value| -> Value {
        match item {
            Value::Vec(_) if matches!(target, Value::Vec(_)) => item.clone(),
            Value::Vec(row) => row.get(column).cloned().unwrap_or(Value::Undef),
            other if column == 0 => other.clone(),
            _ => Value::Undef,
        }
    };
    let find = |target: &Value, all: bool| -> Vec<Value> {
        let mut out = Vec::new();
        for (i, item) in items.iter().enumerate() {
            if equal(&key_of(item, target), target) {
                out.push(Value::Num(i as f64));
                if !all && out.len() >= num_returns {
                    break;
                }
            }
        }
        out
    };
    let all = num_returns == 0;
    match needle {
        Value::Num(_) => {
            let found = find(needle, all);
            if num_returns == 1 {
                found.into_iter().next().map(|v| Value::vec(vec![v])).unwrap_or_else(|| Value::vec(vec![]))
            } else {
                Value::vec(found)
            }
        }
        Value::Str(s) => {
            // A string is searched for in a table only when every row has the column.
            if let Value::Vec(rows) = hay {
                let bad = rows.iter().position(|r| !matches!(r, Value::Vec(row) if row.len() > column));
                if let Some(i) = bad {
                    ev.warn(
                        pos,
                        format!(
                            "search() needs every table row to have column {}; row {i} is {}",
                            column,
                            rows[i].echo_text()
                        ),
                    );
                    return Value::vec(vec![]);
                }
            }
            let mut out = Vec::new();
            for c in s.chars() {
                let target = Value::Str(c.to_string().into());
                let found = find(&target, all);
                if num_returns == 1 {
                    if let Some(v) = found.into_iter().next() {
                        out.push(v);
                    }
                } else {
                    out.push(Value::vec(found));
                }
            }
            Value::vec(out)
        }
        Value::Vec(targets) => {
            let mut out = Vec::new();
            for t in targets.iter() {
                let found = find(t, all);
                if num_returns == 1 {
                    out.push(found.into_iter().next().unwrap_or_else(|| Value::vec(vec![])));
                } else {
                    out.push(Value::vec(found));
                }
            }
            Value::vec(out)
        }
        _ => Value::Undef,
    }
}

/// `rands(min, max, count, seed)`, by position whatever the names, with the
/// numbers OpenSCAD draws ([`super::random`]). A call without a seed goes on
/// from the last seeded one; before any, OpenSCAD's numbers differ from run to
/// run, and ours are those of a fixed seed.
fn rands(ev: &mut Evaluator, pos: Pos, args: &[&Value]) -> Value {
    let numbers: Option<Vec<f64>> = args.iter().map(|v| v.num()).collect();
    let Some(numbers) = numbers.filter(|n| n.len() == 3 || n.len() == 4) else { return Value::Undef };
    let mut ends = [numbers[0], numbers[1]];
    for (end, (sign, which)) in ends.iter_mut().zip([(-1.0, "least"), (1.0, "greatest")]) {
        if !end.is_finite() {
            ev.warn(pos, format!("rands(): the {which} value is not a finite number; half the largest number is used"));
            *end = sign * (f64::MAX / 2.0);
        }
    }
    let [lo, hi] = if ends[0] <= ends[1] { ends } else { [ends[1], ends[0]] };
    let count = if numbers[2].is_finite() {
        numbers[2].abs()
    } else {
        ev.warn(pos, "rands(): the count is not a finite number; one is made");
        1.0
    };
    if count > 1e7 {
        ev.warn(pos, "rands(): more than ten million numbers; none are made");
        return Value::Undef;
    }
    if let Some(value) = numbers.get(3) {
        ev.random = Some(MersenneTwister::new(seed(*value)));
    }
    let generator = ev.random.get_or_insert_with(|| MersenneTwister::new(5489));
    Value::vec((0..count as usize).map(|_| Value::Num(if lo == hi { lo } else { generator.unit() * (hi - lo) + lo })).collect())
}
