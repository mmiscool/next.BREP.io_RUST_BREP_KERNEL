//! Blocks of a stored document that this version cannot read (a newer shape, or
//! damage), taken out of it while a pass over the document updates the rest.
//!
//! A pass that rewrites a document (names brought over, an id renamed, values
//! moved to their new place) works on [`Value`]s and would change, or fill
//! again, what it does not understand. It never meets such a block: [`Aside`]
//! takes all of them out first, at every depth, and puts them back last.

use super::parts_library::unreadable_library_entry;
use serde::Deserialize;
use serde_json::Value;
use std::collections::BTreeSet;

/// Whether the block stored under a document key can be read. Only the host
/// can judge a block whose type lives there (the drawings).
pub type Readable<'a> = &'a dyn Fn(&str, &Value) -> bool;

const LIBRARY: &str = "partsLibrary";

/// Whether a stored block holds nothing: `null`, no text, no rows, no fields.
/// A field without a value is not nothing: its key may name a record.
pub fn empty_block(block: &Value) -> bool {
    match block {
        Value::Null => true,
        Value::String(text) => text.is_empty(),
        Value::Array(rows) => rows.is_empty(),
        Value::Object(fields) => fields.is_empty(),
        _ => false,
    }
}

/// [`Readable`] for the blocks whose types live in the kernel; true for every
/// other key. One that holds nothing can be read whatever its shape.
pub fn block_reads(key: &str, block: &Value) -> bool {
    empty_block(block) || type_reads(key, block)
}

/// Whether a run cannot be given this block although it can be read: it holds
/// nothing, in a shape its type does not take. The run is given none.
pub fn empty_misfit(key: &str, block: &Value) -> bool {
    empty_block(block) && !type_reads(key, block)
}

/// Whether the kernel's type of a block reads it. An array is none of the
/// states (it would read as an empty one).
fn type_reads(key: &str, block: &Value) -> bool {
    match key {
        "metadata" => {
            // Names with records of plain values. (A plain value in the place of
            // a record is kept beside them.)
            let plain = |value: &Value| !value.is_object() && !value.is_array();
            block.as_object().is_some_and(|objects| {
                objects.values().all(|record| plain(record) || record.as_object().is_some_and(|record| record.values().all(plain)))
            })
        }
        "pmi" => block.is_object() && crate::PmiState::deserialize(block).is_ok(),
        "wireHarness" => block.is_object() && crate::WireHarnessState::deserialize(block).is_ok(),
        "assembly" => block.is_object() && crate::AssemblyState::deserialize(block).is_ok(),
        "ports" => Vec::<crate::PortDeclaration>::deserialize(block).is_ok(),
        "weldment" => block.is_object() && super::weldment::State::deserialize(block).is_ok(),
        "expressions" => block.is_string(),
        _ => true,
    }
}

/// [`Readable`] where no host is asked: drawings cannot be judged here, so
/// they are left for the host's own pass over the document.
pub(crate) fn block_reads_without_host(key: &str, block: &Value) -> bool {
    if key == "sheets" { empty_block(block) } else { block_reads(key, block) }
}

/// Whether the block under [`LIBRARY`] is a library; its entries are judged one
/// by one ([`unreadable_library_entry`]).
fn library_reads(block: &Value) -> bool {
    block.is_object() || empty_block(block)
}

/// Whether every block of the document itself can be read, as far as the kernel
/// can judge. An entry of its library is a document of its own.
pub(super) fn own_blocks_read(document: &serde_json::Map<String, Value>) -> bool {
    document.iter().all(|(key, block)| if key == LIBRARY { library_reads(block) } else { block_reads(key, block) })
}

/// What was taken out of a document. `null` stands in its place, so a pass can
/// tell a block that is held from one that is not there.
#[derive(Default)]
pub struct Aside {
    /// JSON pointer and stored value.
    taken: Vec<(String, Value)>,
    /// The documents of the tree a block was taken out of.
    documents: BTreeSet<String>,
    /// The library entries around something taken, the innermost first, with
    /// the signature each had.
    around: Vec<(String, Option<Value>)>,
}

impl Aside {
    /// Take out every block that is not `readable`, every library entry that
    /// cannot be read and every library that is none, at any depth.
    pub fn take(document: &mut Value, readable: Readable<'_>) -> Self {
        let mut aside = Self::default();
        aside.descend(document, "", readable);
        aside
    }

    /// [`Self::take`] for the document's own blocks `keys`, which are known to
    /// be unreadable.
    pub fn take_known(document: &mut Value, keys: &[&str]) -> Self {
        let mut aside = Self::default();
        for key in keys {
            if let Some(block) = document.get_mut(*key) {
                aside.taken.push((format!("/{key}"), block.take()));
            }
        }
        aside
    }

    /// Whether a block was taken out of the document at JSON pointer `path`
    /// (`""` is the outermost).
    pub fn holds_of(&self, path: &str) -> bool {
        self.documents.contains(path)
    }

    fn descend(&mut self, document: &mut Value, path: &str, readable: Readable<'_>) {
        let Some(blocks) = document.as_object_mut() else { return };
        for (key, block) in blocks.iter_mut() {
            let place = format!("{path}/{}", escaped(key));
            if key != LIBRARY {
                if !readable(key, block) {
                    self.taken.push((place, block.take()));
                    self.documents.insert(path.to_string());
                }
                continue;
            }
            if !library_reads(block) {
                self.taken.push((place, block.take()));
                self.documents.insert(path.to_string());
                continue;
            }
            for (name, entry) in block.as_object_mut().into_iter().flatten() {
                let place = format!("{place}/{}", escaped(name));
                if unreadable_library_entry(entry).is_some() {
                    self.taken.push((place, entry.take()));
                    continue;
                }
                let before = self.taken.len();
                if let Some(part) = entry.get_mut("document") {
                    self.descend(part, &format!("{place}/document"), readable);
                }
                if self.taken.len() > before {
                    self.around.push((place, entry.get("sourceSignature").cloned()));
                }
            }
        }
    }

    /// Put everything back where it was. An entry around it whose signature
    /// was made anew in between has it made by `sign` once more, of the whole.
    pub fn put_back(self, document: &mut Value, sign: fn(&str) -> String) {
        for (place, stored) in self.taken {
            // Also where a pass dropped the `null` that stood for it.
            let Some((holder, key)) = place.rsplit_once('/') else { continue };
            if let Some(Value::Object(holder)) = document.pointer_mut(holder) {
                holder.insert(key.replace("~1", "/").replace("~0", "~"), stored);
            }
        }
        for (place, signature) in self.around {
            if let Some(entry) = document.pointer_mut(&place).filter(|entry| entry.get("sourceSignature") != signature.as_ref()) {
                entry["sourceSignature"] = Value::String(sign(&entry["document"].to_string()));
            }
        }
    }
}

/// A key as a step of a JSON pointer.
fn escaped(key: &str) -> String {
    key.replace('~', "~0").replace('/', "~1")
}

