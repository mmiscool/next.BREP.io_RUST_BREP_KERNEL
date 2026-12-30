//! What a KiCad board or project says that changes nothing BREP makes or
//! checks: kept as it was read, named by the import, and written back by a
//! KiCad export. Nothing here is drawn, filled, measured or plotted.

use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};
use uuid::Uuid;

/// Format version of a document whose board keeps KiCad settings: an earlier
/// build would drop them without a word, so it refuses the document.
pub const KEPT_DOCUMENT_VERSION: u32 = 37;

/// One drawing, text or dimension on a KiCad user layer, which no film shows.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct KeptDrawing {
    /// Its layer by KiCad's own name, such as `Dwgs.User`.
    pub layer: String,
    /// The item as the board file has it.
    pub source: String,
}

/// KiCad settings kept for a KiCad export ([`super::Board::kept`]).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Kept {
    /// `aux_axis_origin` and `grid_origin`, each as the two numbers KiCad wrote.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub origins: BTreeMap<String, String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub drawings: Vec<KeptDrawing>,
    /// Board rules by KiCad's name.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub rules: BTreeMap<String, Value>,
    /// Drawing settings by net class and KiCad's name.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub classes: BTreeMap<String, BTreeMap<String, Value>>,
    /// Stackup colours by layer.
    #[serde(default, skip_serializing_if = "BTreeMap::is_empty")]
    pub colours: BTreeMap<String, String>,
    /// Rule areas in which KiCad places parts automatically.
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub placement_areas: BTreeSet<Uuid>,
    /// Parts locked against moving in KiCad.
    #[serde(default, skip_serializing_if = "BTreeSet::is_empty")]
    pub locked_parts: BTreeSet<Uuid>,
}

impl Kept {
    pub fn is_empty(&self) -> bool {
        *self == Self::default()
    }
}
