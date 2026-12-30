//! Blocks of a saved document that are there but that this version of the app
//! cannot read (a newer shape, or damage). Such a block is UNREADABLE, never
//! empty: its stored value stays as it is through load, edits elsewhere, undo,
//! save and copy, a write to it is refused ([`crate::history::History::block_readable`]),
//! and an export that would leave its content out is refused too.
//!
//! The parts library is one block of many parts. One part that cannot be read
//! does not make the library unreadable: it stays raw and is named
//! ([`brep_kernel::PartsLibraryEntry::unreadable`]).

use crate::attribute_locks::LOCKS;
use crate::engine_state::{stock_plan::{self, KEY as STOCK_PLAN}, PART_ATTRIBUTES};
use brep_instructions::model::{Instructions, BLOCK_KEY as INSTRUCTIONS};
use brep_kernel::unreadable_library_entry;
use brep_simulation::model::{Simulation, BLOCK_KEY as SIMULATION};
use serde::Deserialize;
use serde_json::Value;

/// The parts library's key. Beside the document in memory, so not in [`BLOCKS`].
pub const PARTS_LIBRARY: &str = "partsLibrary";
pub const PMI: &str = "pmi";
pub const WIRE_HARNESS: &str = "wireHarness";
pub const WELDMENT: &str = "weldment";

pub const METADATA: &str = "metadata";
pub const EXPRESSIONS: &str = "expressions";
pub const FAMILY_TABLE: &str = brep_kernel::family::FAMILY_TABLE_KEY;
pub const TEMPLATE_INPUTS: &str = "templateInputs";
pub const DOCUMENT_CLASS: &str = "documentClass";
pub(crate) const ASSEMBLY: &str = "assembly";
pub(crate) const CAM: &str = "cam";
pub(crate) const PORTS: &str = "ports";
pub(crate) const MOUNT: &str = "mount";
pub(crate) const DIAGRAM: &str = "diagram";
pub(crate) const SYMBOL: &str = "symbol";
pub(crate) const PADS: &str = "pads";
pub(crate) const PCB: &str = crate::history::PCB;

/// The blocks that are read into a state and written back whole from it, so
/// that one read as empty would be lost at the first edit.
pub(crate) const BLOCKS: [&str; 22] = [
    crate::sheets::SHEETS,
    PMI,
    WIRE_HARNESS,
    WELDMENT,
    METADATA,
    EXPRESSIONS,
    PORTS,
    MOUNT,
    PART_ATTRIBUTES,
    LOCKS,
    STOCK_PLAN,
    FAMILY_TABLE,
    TEMPLATE_INPUTS,
    DOCUMENT_CLASS,
    DIAGRAM,
    SYMBOL,
    PADS,
    PCB,
    ASSEMBLY,
    CAM,
    SIMULATION,
    INSTRUCTIONS,
];

/// What a person reads where block `key` cannot be read.
pub fn sentence(key: &str) -> String {
    let (what, many) = match key {
        crate::sheets::SHEETS => ("The drawings", true),
        PMI => ("The annotations and saved views (PMI)", true),
        WIRE_HARNESS => ("The wire harness", false),
        WELDMENT => ("The weldment settings", true),
        METADATA => ("The colours and object attributes", true),
        EXPRESSIONS => ("The expressions", true),
        PORTS => ("The connection points", true),
        MOUNT => ("The mounting position", false),
        PART_ATTRIBUTES => ("The part attributes", true),
        LOCKS => ("The locks on the part attributes", true),
        STOCK_PLAN => ("The stock plan", false),
        FAMILY_TABLE => ("The family table", false),
        TEMPLATE_INPUTS => ("The template inputs", true),
        DOCUMENT_CLASS => ("The document class", false),
        DIAGRAM => ("The circuit diagram", false),
        SYMBOL => ("The schematic symbol", false),
        PADS => ("The footprint", false),
        PCB => ("The circuit board", false),
        ASSEMBLY => ("The assembly constraints", true),
        CAM => ("The CAM setups and operations", true),
        SIMULATION => ("The motion studies", true),
        INSTRUCTIONS => ("The manufacturing instructions", true),
        _ => ("The parts library", false),
    };
    brep_kernel::unreadable_sentence(what, many)
}

/// [`sentence`] for the stored `block` of `key`: a board's says what is wrong
/// with it, which its editor can often mend.
fn sentence_of(key: &str, block: &Value) -> String {
    match key {
        PCB => crate::engine_state::board_problem(block).unwrap_or_else(|| sentence(key)),
        _ => sentence(key),
    }
}

/// Whether block `key` with the stored value `block` can be read, by the reader
/// the app uses for it. An empty one holds nothing that could be lost; of a
/// board only `null` is none.
pub(crate) fn reads(key: &str, block: &Value) -> bool {
    if key == PCB {
        return crate::engine_state::board_problem(block).is_none();
    }
    if brep_kernel::empty_block(block) {
        return true;
    }
    match key {
        // Not an array: it would read as an empty state.
        crate::sheets::SHEETS => block.is_object() && crate::sheets::SheetState::deserialize(block).is_ok(),
        EXPRESSIONS => block.is_string(),
        MOUNT => brep_kernel::mount_from_block(block).is_ok(),
        PART_ATTRIBUTES => block.is_object(),
        LOCKS => block.is_array(),
        STOCK_PLAN => stock_plan::reads(block),
        FAMILY_TABLE => block.is_object() && brep_kernel::family::FamilyTable::deserialize(block).is_ok(),
        TEMPLATE_INPUTS => template_inputs(block),
        DOCUMENT_CLASS => matches!(block.as_str(), Some("" | "normal" | "family" | "template" | "instructions")),
        CAM => crate::cam_document::load(Some(block)).is_ok(),
        SIMULATION => Simulation::stored(Some(block)).is_ok(),
        INSTRUCTIONS => Instructions::from_value(block).is_ok(),
        // An older program's "none", found in a saved board.
        DIAGRAM if *block == serde_json::json!({"components": null}) => true,
        DIAGRAM => brep_ecad_core::Document::from_value(block.clone()).is_ok_and(|sheet| sheet.kind == brep_ecad_core::DocumentKind::Wiring),
        SYMBOL => brep_ecad_core::Symbol::deserialize(block).is_ok(),
        PADS => brep_ecad_core::board::Footprint::deserialize(block).is_ok(),
        _ => brep_kernel::block_reads(key, block),
    }
}

/// The shape of the marked inputs of a template. Their type is the app's, and
/// the server has its own copy of it.
fn template_inputs(block: &Value) -> bool {
    let input = |input: &Value| {
        input.get("name").is_some_and(Value::is_string)
            && input.get("label").is_none_or(Value::is_string)
            && ["min", "max"].iter().all(|key| input.get(*key).is_none_or(|limit| limit.is_null() || limit.is_number()))
            && input.get("choices").is_none_or(|list| list.as_array().is_some_and(|list| list.iter().all(Value::is_string)))
    };
    block.as_array().is_some_and(|inputs| inputs.iter().all(input))
}

/// The keys of [`BLOCKS`] that `document` holds and that cannot be read.
pub(crate) fn blocks(document: &Value) -> Vec<&'static str> {
    BLOCKS.into_iter().filter(|key| document.get(*key).is_some_and(|block| !reads(key, block))).collect()
}

/// Whether a stored parts library, as a whole, cannot be read.
pub(crate) fn library(stored: &Value) -> bool {
    !stored.is_object() && !brep_kernel::empty_block(stored)
}

/// The parts of a stored library that cannot be read, by name.
pub fn parts(library: &Value) -> Vec<&str> {
    let entries = library.as_object().into_iter().flatten();
    entries.filter(|(_, entry)| unreadable_library_entry(entry).is_some()).map(|(name, _)| name.as_str()).collect()
}

/// `document` without the blocks that cannot be read, and without empty ones a
/// run would stumble over: what a run is given, so the rest of the model still
/// builds.
pub(crate) fn strip(document: &mut Value, unreadable: &[&'static str]) {
    if let Some(object) = document.as_object_mut() {
        for key in unreadable {
            object.shift_remove(*key);
        }
        object.retain(|key, block| !brep_kernel::empty_misfit(key, block));
    }
}

/// [`strip`] for a document that is only parsed to check a proposed change.
pub(crate) fn strip_all(document: &mut Value) {
    strip(document, &blocks(document));
    if document.get(PARTS_LIBRARY).is_some_and(library) {
        strip(document, &[PARTS_LIBRARY]);
    }
}

/// What of a document's content an output needs.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum Needs {
    /// Which bodies are built, and how.
    Body,
    /// The bodies and everything else a file of the model holds.
    Whole,
}

/// The blocks of one document an output that needs `needs` is made from.
fn needed(needs: Needs) -> &'static [&'static str] {
    const WHOLE: [&str; 8] = [WELDMENT, EXPRESSIONS, PORTS, ASSEMBLY, PCB, WIRE_HARNESS, METADATA, PART_ATTRIBUTES];
    match needs {
        Needs::Body => &WHOLE[..5],
        Needs::Whole => &WHOLE,
    }
}

/// Why an output that needs `needs` cannot be made whole from `document`, whose
/// blocks `unreadable` cannot be read.
pub(crate) fn missing(document: &Value, unreadable: &[&'static str], needs: Needs) -> Option<String> {
    needed(needs).iter().find(|key| unreadable.contains(key)).map(|key| sentence_of(key, &document[*key]))
}

/// [`missing`] for a parts library: it, or a part in it at any depth, holds
/// something that cannot be read.
pub(crate) fn missing_in(stored: &Value, needs: Needs) -> Option<String> {
    if library(stored) {
        return Some(sentence(PARTS_LIBRARY));
    }
    if let Some(name) = parts(stored).first() {
        return Some(brep_kernel::unreadable_part_sentence(name));
    }
    stored.as_object()?.values().filter_map(|entry| entry.get("document")).find_map(|part| {
        let bad = |key: &&&str| part.get(**key).is_some_and(|block| !reads(key, block));
        let own = needed(needs).iter().find(bad).map(|key| sentence_of(key, &part[*key]));
        own.or_else(|| unplaced(part)).or_else(|| missing_in(part.get(PARTS_LIBRARY)?, needs))
    })
}

/// The first part placed in the sub-assembly `document` whose mounting position
/// cannot be read. Its component fails there, which nothing above says while
/// the sub-assembly is shown from its stored bodies. A part placed at the top
/// fails in the open document's own run.
fn unplaced(document: &Value) -> Option<String> {
    let placed = document["features"].as_array()?.iter().filter(|feature| {
        feature["type"].as_str().is_some_and(crate::engine_state::is_acomp_feature_type)
    });
    let bad = |name: &&str| document[PARTS_LIBRARY][*name]["document"].get(MOUNT).is_some_and(|mount| !reads(MOUNT, mount));
    placed.filter_map(|feature| feature["inputParams"]["partName"].as_str()).map(str::trim).find(bad).map(brep_kernel::unreadable_part_sentence)
}

