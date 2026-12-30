//! OpenSCAD's objects: named values in the order they were first given.

use std::collections::HashMap;
use std::rc::Rc;

use super::ast::Pos;
use super::eval::Evaluator;
use super::value::{equal, Value};

#[derive(Debug, Default)]
pub struct Object {
    entries: Vec<(Rc<str>, Value)>,
    places: HashMap<Rc<str>, usize>,
    /// How deeply vectors and objects nest in it.
    pub depth: u32,
}

impl Object {
    fn new(entries: Vec<(Rc<str>, Value)>) -> Object {
        let depth = 1 + entries.iter().map(|(_, v)| v.depth()).max().unwrap_or(0);
        let places = entries.iter().enumerate().map(|(i, (k, _))| (k.clone(), i)).collect();
        Object { entries, places, depth }
    }

    /// The named values of a built-in function's answer.
    pub fn of(entries: Vec<(&str, Value)>) -> Object {
        Object::new(entries.into_iter().map(|(k, v)| (k.into(), v)).collect())
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn has(&self, key: &str) -> bool {
        self.places.contains_key(key)
    }

    pub fn keys(&self) -> impl Iterator<Item = &Rc<str>> {
        self.entries.iter().map(|(k, _)| k)
    }

    /// The value of `key`. A function with a parameter named `this` is given
    /// the object it is read from.
    pub fn get(self: &Rc<Object>, key: &str) -> Value {
        let Some(&place) = self.places.get(key) else { return Value::Undef };
        match &self.entries[place].1 {
            Value::Function(c) | Value::Method(c, _) if c.literal.params.iter().any(|p| p.name == "this") => Value::Method(c.clone(), self.clone()),
            v => v.clone(),
        }
    }

    /// Equal whatever the order of the names.
    pub fn equals(self: &Rc<Object>, other: &Rc<Object>) -> bool {
        Rc::ptr_eq(self, other) || self.len() == other.len() && self.keys().all(|k| other.has(k) && equal(&self.get(k), &other.get(k)))
    }

    /// As `echo` prints it: `{ a : 1, "b c" : 2 }`.
    pub fn write(&self, out: &mut String) {
        out.push('{');
        for (i, (key, value)) in self.entries.iter().enumerate() {
            out.push_str(if i > 0 { ", " } else { " " });
            let plain = key.chars().enumerate().all(|(i, c)| c == '_' || c == '$' || c.is_ascii_alphabetic() || i > 0 && c.is_ascii_digit());
            if plain { out.push_str(key) } else { write_quoted(key, out) }
            out.push_str(" : ");
            match value {
                Value::Str(s) => write_quoted(s, out),
                v => out.push_str(&v.echo_text()),
            }
        }
        out.push_str(" }");
    }
}

fn write_quoted(s: &str, out: &mut String) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c => out.push(c),
        }
    }
    out.push('"');
}

/// `object(...)`: its arguments from left to right, each setting a name
/// (`a = 1`), copying an object, or a list of `[name, value]` to set and
/// `[name]` to take away. Anything else makes it undef, with a warning.
pub fn object(ev: &mut Evaluator, args: &[(Option<String>, Value)], pos: Pos) -> Value {
    // A name taken away leaves a gap; given again, it goes to the end.
    let mut entries: Vec<Option<(Rc<str>, Value)>> = Vec::new();
    let mut places: HashMap<Rc<str>, usize> = HashMap::new();
    let mut set = |key: Rc<str>, value: Option<Value>| match (places.get(&key).copied(), value) {
        (Some(at), Some(value)) => entries[at] = Some((key, value)),
        (None, Some(value)) => {
            places.insert(key.clone(), entries.len());
            entries.push(Some((key, value)));
        }
        (Some(at), None) => {
            entries[at] = None;
            places.remove(&key);
        }
        (None, None) => {}
    };
    for (n, (name, value)) in args.iter().enumerate() {
        match (name, value) {
            (Some(name), value) => set(name.as_str().into(), Some(value.clone())),
            (None, Value::Object(o)) => o.entries.iter().for_each(|(k, v)| set(k.clone(), Some(v.clone()))),
            (None, Value::Vec(list)) => {
                for entry in list.iter() {
                    let pair = if let Value::Vec(pair) = entry { pair.as_slice() } else { &[] };
                    match pair {
                        [Value::Str(key)] => set(key.clone(), None),
                        [Value::Str(key), value] => set(key.clone(), Some(value.clone())),
                        _ => {
                            ev.warn(pos, format!("object(): argument {n} holds {}, which is neither [name, value] nor [name]; it reads as undef", entry.echo_text()));
                            return Value::Undef;
                        }
                    }
                }
            }
            (None, other) => {
                ev.warn(pos, format!("object(): argument {n} is neither an object nor a list but {}; it reads as undef", other.type_name()));
                return Value::Undef;
            }
        }
    }
    Value::Object(Rc::new(Object::new(entries.into_iter().flatten().collect())))
}
