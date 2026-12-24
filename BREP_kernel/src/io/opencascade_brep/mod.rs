//! OpenCASCADE BRep text (`.brep`, `.brp`) import and export.
//!
//! Written from the published description of the format ("BRep Format").
//!
//! * [`import_opencascade_brep`] reads versions 1 to 3 (`reader`), places and
//!   evaluates their geometry (`geometry`), and translates each body to Part
//!   21 for the STEP importer (`to_step`).
//! * [`export_opencascade_brep`] writes version 1 text (`writer`).
//!
//! The format states no unit; lengths are millimetres both ways.

mod geometry;
mod import;
mod reader;
mod to_step;
mod writer;


pub(crate) use geometry::Affine;
pub use import::{import_opencascade_brep, import_opencascade_brep_report, OpencascadeBrepImportReport};
pub use writer::{export_opencascade_brep, export_opencascade_brep_report, OpencascadeBrepExportReport};

/// Whether `text` is OpenCASCADE BRep text: it starts with the content line
/// `DBRep_DrawableShape` or with the version line. A native document is JSON
/// and never does.
pub fn is_opencascade_brep_text(text: &str) -> bool {
    let start = text.trim_start_matches(['\u{feff}', ' ', '\t', '\r', '\n']);
    start.starts_with("DBRep_DrawableShape") || start.starts_with("CASCADE Topology V")
}

/// Whether `bytes` are the binary form of the format, which is recognised to
/// be refused by name: its layout is not published.
pub fn is_opencascade_brep_binary(bytes: &[u8]) -> bool {
    let start = bytes.iter().position(|b| !b.is_ascii_whitespace()).unwrap_or(0);
    bytes[start..].starts_with(b"Open CASCADE Topology V")
}
