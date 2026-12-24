//! FreeCAD document (`.FCStd`) import and export.
//!
//! Written from the published description of the format ("File Format FCStd"):
//! a ZIP holding `Document.xml` (the objects and their properties) and one
//! OpenCASCADE BRep file per shape.
//!
//! * [`import_fcstd`] reads the objects (`document`), walks what the document
//!   shows (`import`) and reads each shape with [`crate::opencascade_brep`].
//!   The feature history is not rebuilt: an object comes in as its final shape.
//! * [`export_fcstd`] writes one `Part::Feature` per solid (`export`).
//!
//! Lengths are millimetres both ways.

mod document;
mod export;
mod import;


pub use export::export_fcstd;
pub use import::{import_fcstd, FcstdImport};

/// The part of the package every document has.
const DOCUMENT: &str = "Document.xml";
