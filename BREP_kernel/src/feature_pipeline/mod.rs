//! Feature-history execution with exact name resolution and stable output names.
//!
//! [`execute_history`] updates its live [`SceneMap`] after every feature. Reference
//! parameters resolve by exact name; misses produce structured `unresolved`
//! entries in [`FeatureResult`]. Output names must preserve saved-document naming
//! conventions because later features store those names as references.
//!
//! Feature descriptors retain `{type, inputParams, persistentData, timestamp}`.
//! Numeric parameters accept literals or expressions evaluated against [`Env`].
//!
//! Registry borrows stay local to each operation and never span feature execution.
//! Features call Rust operations directly, preserving names on resident solids.
//! Removed scene solids and consumed intermediates must release their handles.

pub mod extension;

/// Reject known-invalid cylinder literals before a recipe mutation. Expressions
/// remain evaluated by the feature, which applies the same radius rule.
pub fn validate_literal_feature_params(feature_type: &str, params: &serde_json::Value) -> Result<(), String> {
    if feature_type == "P.CY" {
        if let Some(radius) = params.get("radius").and_then(|v| v.as_f64().or_else(|| v.as_str().and_then(|s| s.trim().parse::<f64>().ok()))) {
            features::cylinder::validate_radius(radius)?;
        }
    }
    Ok(())
}


use serde::{Deserialize, Serialize};
use std::collections::{BTreeSet, HashMap};
use std::sync::Arc;
use wasm_bindgen::prelude::*;

use crate::{KernelRefusal, NurbsCurve, Vec3};

// The scene component concept (assemblies): component records + per-instance
// entity-name namespacing at the component boundary. See component.rs.
pub(crate) mod component;
pub use component::{component_namespace, component_namespace_with_library, ComponentRecord};
// A family seed's table and its pure functions (rewrite, effective row,
// fingerprints), shared by the CAD app and the PLM server. See family.rs.
pub mod family;
pub mod links;
// The per-document parts library (assemblies): unique part payloads the ACOMP
// instance feature references by name; kernel-resident, request-seeded,
// GC'd at the end of every history run. See parts_library.rs.
pub(crate) mod parts_library;
pub use parts_library::{
    add_part_to_library, add_part_to_library_impl, install_parts_library, missing_library_parts,
    parts_library_json, parts_library_map, parts_library_revision, refresh_library_entry,
    unreadable_library_entry, unreadable_part_sentence, unreadable_sentence,
    refresh_library_entry_impl, same_build, follow_saved_rows, follow_saved_rows_known, kernel_source_stamp,
    PartsLibraryEntry, PartsLibraryMap, stable_json_hash, part_pin_geometry, PartPinGeometry,
};
// Assembly constraint state + lifecycle: the `assembly` history block, the
// ten constraint schemas, the mate-mapping + solve tail, and the exported
// constraint-mutation ABI. See assembly.rs.
pub mod assembly;
/// Wire-harness routing: the document's `wireHarness` block, the sided port
/// graph, per-connection routes and the bundle solids — solved at the tail of
/// every run like `assembly` (see `wire_harness.rs`).
pub mod wire_harness;
/// A part's symbol pins ARE its harness ports, bound by label (eCAD plan
/// decision 8): the pin/port report, following an edit from one side to the
/// other, and resolving a placed part's pin to its port id (see `part_pins.rs`).
pub mod part_pins;
/// A part's mount frame: how it sits on its footprint, applied to every
/// instance (see `part_mount.rs`).
pub mod part_mount;
pub mod frame_corner;
pub mod frame_section;
// Rename a feature and every name built from its id, in one document edit.
pub mod aside;
pub mod rename;
mod feature_types;
pub use feature_types::canonical_type;
pub mod naming_update;
mod rim_halves;
mod held_names;
pub mod later_features;
pub mod hold_later;
// The OpenSCAD import: a program's CSG tree written as a feature history.
pub mod openscad_history;
mod openscad_section;
mod openscad_mesh_flat;
mod openscad_hull2;
mod openscad_polyhedron;
mod openscad_polyhedron_touch;
mod openscad_taper;
mod openscad_twist;
pub mod pmi;
pub mod ports;
pub use features::import3d::imported_solid_names;
pub(crate) use features::import3d::imported_names;
pub use assembly::{AssemblyState, ConstraintEntry};
mod expression;
pub(crate) mod loop_nesting;
#[path = "features/mod.rs"]
pub(crate) mod features;
pub use features::common::{first_reference_name, reference_names};
pub use features::weld::{FaceSeam, FilletJoint, FilletRun, FilletSide, JointRun, discover_face_seams, has_controlled_fillet_stations};
pub use features::weld::groove::{CircumferentialGroove, DoubleGrooveFill, GrooveBand, GrooveFill};
pub use features::member::MemberCut;
pub use features::member_bend::{
    CompanyBendFrame, CompanyBendSection, CompanyFrameRule, MemberBend, MemberBendEndTrim,
    MemberBendProfile, MemberBendSection, MemberBendStations, MemberBendStockPlan,
};
pub use features::weld::is_weld_type;
pub use features::gear::is_gear_type;
pub use features::offset_shell_wall_groups::shell_walls_with_own_thickness;
pub use features::hole::{standard_hole_size, StandardHoleSize};
/// The NURBS Solid's cage resolver, which the engine's cage editor reads its
/// handles through (`resolve_cage`, `primitive_cage`, `has_persisted_cage`).
pub use features::nurbs_solid;
pub(crate) use features::transform::bbox_center as transform_bbox_center;
// Transform Face's default pivot over a replayed prefix: the value the app
// stores into `pivot` when a face selection is committed, computed by the same
// resolution and centre the feature falls back to for a null pivot.
pub use features::transform_face::{face_transform_pivot, reference_point as face_transform_reference_point, DEFAULT_PIVOT_KEY as TRANSFORM_FACE_DEFAULT_PIVOT_KEY};
/// Whether `id` has the form of a Pattern Component's id (`APAT<digits>`).
pub fn is_pattern_component_id(id: &str) -> bool {
    features::assembly_pattern::is_pattern_id(id)
}

/// A Pattern Component instance id (`APAT1.ACOMP3.i4`) as `(pattern, seed, n)`;
/// the seed may be an earlier pattern's instance (`APAT2.APAT1.ACOMP3.i2.i3`).
pub fn pattern_component_instance(id: &str) -> Option<(String, String, i64)> {
    features::assembly_pattern::parse_instance_id(id).map(|(p, s, n)| (p.to_string(), s.to_string(), n))
}

/// The part Pattern's `suppressed` instance numbers, as the feature reads them.
pub fn pattern_parse_suppressed(value: Option<&serde_json::Value>) -> Vec<i64> {
    features::pattern::parse_suppressed(value).into_iter().collect()
}
// The native IMPORT3D payload encoder: finished solids → an `io/snapshot`
// payload carrying IMPORT3D's own names, ready to become an
// `inputParams.nativeBrep` part document. Lives WITH the feature that reads it
// back (one naming convention, one implementation); exported for the import
// lanes that build part documents.
pub use features::import3d::{native_import_payload, native_import_payload_named, native_import_payload_with_appearance};
pub(crate) mod scene_metadata;
// The Colour field every body-making feature carries; resolved at the run's
// tail into a side map of its own, never into the metadata store.
pub mod colour;
pub use colour::scene_field_colours;
// The scene-metadata isolation bracket, for out-of-crate producers that encode a
// payload against a LIVE document (the STEP-assembly import lane).
pub use scene_metadata::IsolatedSceneMetadata;
// The colour-only read of the name-keyed store: THREAD-LOCAL, so a caller whose
// history runs off-thread must read it runner-side (`io/appearance.rs`).
pub use scene_metadata::{scene_copy_sources, scene_metadata_colors_json, scene_metadata_part_colors_json, scene_metadata_weld_colors_json};
mod schema;
// The kernel-owned feature-schema catalogue, reachable by NATIVE Rust consumers
// (the engine-native egui UI in brep-app, via a brep-render re-export) — the same
// definitions the wasm `feature_schemas_json` export serves the caller's feature registry.
pub use schema::feature_schema_catalogue;
pub use schema::{feature_hidden_params, schema_hidden_params};
pub mod context_offer;
// Selection-context applicability: the per-feature show/no-show predicates the
// app's context bar runs against the current selection (schema.rs's sibling —
// definitions live with each feature, this only aggregates).
pub use context_offer::{feature_context_applicable, SelectionProbe};
#[path = "sheet_metal/mod.rs"]
mod sheet_metal;
// Flat-pattern (unfold) → 2D vector export, for the native engine's export lane.
// Keyed by resident handle so `SheetTree` stays private to the pipeline.
pub use sheet_metal::{flat_pattern_dxf, flat_pattern_svg, is_sheet_metal_handle, sheet_metal_thickness};

pub use expression::{format_expressions, Env};
// The sketch loop-id write-back (the editor calls it on commit) — the
// persistence half of the per-loop face-naming scheme. See
// `features/sketch/loop_ids.rs`.
pub use features::sketch::assign_sketch_loop_ids;
pub use features::sketch::text::expand_text as expand_sketch_text;

// ===========================================================================
// Descriptor — the serialized `{ type, inputParams, persistentData, timestamp }`
// ===========================================================================

/// One feature as serialized by `PartHistory.toSerializable`. Permissive: unknown
/// fields are ignored, so an entire saved part file's `features[]` deserializes
/// as-is. `input_params` stays a `serde_json::Value` (an object) so features read
/// their own params with their own type knowledge (which params are numeric).
// `persistent_data` / `timestamp` are contract pass-throughs (round-tripped for
// features that need them, e.g. hole/pattern persistent state); not read yet.
#[allow(dead_code)]
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FeatureDescriptor {
    #[serde(rename = "type", default)]
    pub feature_type: String,
    #[serde(rename = "inputParams", default)]
    pub input_params: serde_json::Value,
    #[serde(rename = "persistentData", default)]
    pub persistent_data: serde_json::Value,
    /// The feature's place in the document's [`HistoryRequest::held_later`]:
    /// it was saved before what follows a feature stopped changing its body
    /// ([`later_features`]). Kept as it is written, whatever it is: one that
    /// cannot be read is not the same as none.
    #[serde(default, rename = "heldAt", deserialize_with = "de_as_written", skip_serializing_if = "Option::is_none")]
    pub held_at: Option<serde_json::Value>,
    /// The feature was made when a face boundary of one closed edge was swept
    /// as two half walls, and is built so still ([`rim_halves`]).
    #[serde(default, rename = "rimHalves", deserialize_with = "de_as_written", skip_serializing_if = "Option::is_none")]
    pub rim_halves: Option<serde_json::Value>,
    /// Opaque pass-through (any shape) so one odd saved file cannot fail the parse.
    #[serde(default)]
    pub timestamp: Option<serde_json::Value>,
}

/// The `execute_history_json` request: the expression source, the configurator
/// state, and the ordered feature list. Permissive — a whole saved part file
/// parses as a request (extra top-level fields ignored).
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct HistoryRequest {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub weldment: Option<weldment::State>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub plugins: Vec<extension::PluginPin>,
    /// The face-naming version the document's names are spelled in
    /// ([`naming_update`]); 0 when it carries none. [`execute_history_json`]
    /// brings an older document up to date before it runs.
    #[serde(default, rename = "namingVersion", skip_serializing_if = "is_zero")]
    pub naming_version: u64,
    /// The number of the rule that says what a feature is told about the
    /// features after it ([`later_features::LATER_RULE`]); 0 when the document
    /// was saved before there was one.
    #[serde(default, rename = "laterRule", skip_serializing_if = "is_zero")]
    pub later_rule: u64,
    /// The number of the rule that says which features sweep a face boundary
    /// of one closed edge as one wall ([`rim_halves`]); 0 when the document
    /// was saved before there was one.
    #[serde(default, rename = "rimRule", skip_serializing_if = "is_zero")]
    pub rim_rule: u64,
    /// What the followers of the document's older features held when it was
    /// brought over ([`later_features::HeldLater`]), read by
    /// [`later_features`] alone.
    #[serde(default, rename = "heldLater", skip_serializing_if = "Option::is_none")]
    pub held_later: Option<serde_json::Value>,
    #[serde(default, deserialize_with = "de_string_lenient")]
    pub expressions: String,
    #[serde(default)]
    pub configurator: serde_json::Value,
    #[serde(default)]
    pub features: Vec<FeatureDescriptor>,
    /// One-shot execution directive: rebuild these features even if their inputs
    /// match the cache (for example, when a dimension drag is finalized). Their
    /// consumers follow the usual dirty wavefront. Not part of the saved model.
    #[serde(default, rename = "forceRebuild", skip_serializing_if = "Vec::is_empty")]
    pub force_rebuild: Vec<String>,
    /// One-shot execution directive: a placed part whose snapshot another
    /// kernel build made is SHOWN from that snapshot instead of rebuilt, and
    /// listed in [`HistoryResult::stale_parts`] for a later run without this
    /// directive to rebuild. What an app opening a document asks for, so the
    /// model appears at once; the default (`false`) rebuilds as always. Not
    /// part of the saved model.
    #[serde(default, rename = "deferStaleParts", skip_serializing_if = "std::ops::Not::not")]
    pub defer_stale_parts: bool,
    /// Keep associative caches until the user explicitly requests an update.
    #[serde(default, rename = "delayLinkUpdate", skip_serializing_if = "std::ops::Not::not")]
    pub delay_link_update: bool,
    /// Stop AFTER executing the feature with this id (the editor's "stop at the
    /// expanded feature"). The features past the stop stay in the request so the
    /// incremental cache RETAINS their entries — expanding/collapsing a panel
    /// must not thrash the cache (marshal-side truncation would free them).
    #[serde(default, rename = "stopAtId")]
    pub stop_at_id: Option<String>,
    /// Stop BEFORE executing the feature with this id.
    #[serde(default, rename = "stopBeforeId")]
    pub stop_before_id: Option<String>,
    /// The assembly constraint block: `{ constraints, idCounter }`.
    /// Absent on every non-assembly document (and omitted on re-serialize, so
    /// componentless files persist byte-identically). Solved at the tail of
    /// every run; see `assembly.rs`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub assembly: Option<assembly::AssemblyState>,
    /// The wire-harness block: `{ connections, idCounter, buildBundles }`.
    /// Absent on every document without harness connections (and omitted on
    /// re-serialize). Routed at the tail of every run; see `wire_harness.rs`.
    #[serde(default, rename = "wireHarness", skip_serializing_if = "Option::is_none")]
    pub wire_harness: Option<wire_harness::WireHarnessState>,
    /// The PMI block: `{ views: [{ id, name, camera, display, annotations }],
    /// idCounter }`. Absent on every document without PMI (and omitted on
    /// re-serialize). Resolved at the tail of every run; see `pmi.rs`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub pmi: Option<pmi::PmiState>,
    /// Render level-of-detail factor for DISPLAY tessellation (the app's "LOD
    /// factor" setting). `execute_history` ignores it — it rides on the request
    /// only because the request is the serialized run boundary the display runner
    /// receives, and the runner scales its per-solid chord tolerance by it
    /// (higher = coarser mesh). Defaults to `1.0` (the "Normal" preset) so a saved
    /// file / seed request with no `displayLod` tessellates exactly as before.
    #[serde(default = "default_display_lod", rename = "displayLod")]
    pub display_lod: f64,
    /// The parts library block: unique part
    /// payloads the ACOMP instance features reference by name. Ingested into
    /// the kernel-resident library at the start of every run (this is how a
    /// LOADED document seeds it); SAVE serializes `parts_library_json()` back
    /// out — never this loaded block (see parts_library.rs).
    #[serde(default, rename = "partsLibrary")]
    pub parts_library: parts_library::PartsLibraryMap,
    /// The declared-ports block: the part's connection points as DATA, a
    /// sibling of `features` (see `ports.rs`). Absent on every document that
    /// declares none (and omitted on re-serialize). Resolved at the tail of
    /// every run, against the finished scene.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub ports: Vec<ports::PortDeclaration>,
    /// The EXPLICIT encapsulation mark: `true` hides this document's children
    /// behind its declared ports, `false` keeps them reachable. Absent means
    /// derive it — see [`ports::document_is_boundary`].
    #[serde(default, rename = "portBoundary", skip_serializing_if = "Option::is_none")]
    pub port_boundary: Option<bool>,
    /// Whether the document carries a `pcb` block, which makes it a board and
    /// therefore a port boundary by construction. Presence ONLY: the block
    /// itself is eCAD's and the kernel neither reads nor rewrites it, so this
    /// never serializes back out.
    #[serde(
        default,
        rename = "pcb",
        deserialize_with = "de_present",
        skip_serializing
    )]
    pub pcb_present: bool,
}

/// Deserialize any value as "it was there" - see [`HistoryRequest::pcb_present`].
fn de_present<'de, D>(deserializer: D) -> Result<bool, D::Error>
where
    D: serde::Deserializer<'de>,
{
    serde::Deserialize::deserialize(deserializer).map(|_: serde::de::IgnoredAny| true)
}

/// A key that is there reads as `Some`, `null` included.
fn de_as_written<'de, D: serde::Deserializer<'de>>(deserializer: D) -> Result<Option<serde_json::Value>, D::Error> {
    serde_json::Value::deserialize(deserializer).map(Some)
}

fn is_zero(value: &u64) -> bool {
    *value == 0
}

/// The "Normal" render LOD — the [`HistoryRequest::display_lod`] serde default.
fn default_display_lod() -> f64 {
    1.0
}

/// Accept `null`/missing as `""` for a string field (saved files sometimes store
/// `expressions: null`).
fn de_string_lenient<'de, D>(deserializer: D) -> Result<String, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let value = Option::<String>::deserialize(deserializer)?;
    Ok(value.unwrap_or_default())
}

// ===========================================================================
// Result — the per-feature output contract the caller consumes
// ===========================================================================

/// A solid produced by a feature: its resident handle, its solid name, and its
/// named faces/edges (`(topology_id, name)`). the caller tessellates/pulls names via the
/// handle; the scene-map registers the names for downstream reference resolution.
#[derive(Debug, Clone, Default, Serialize)]
pub struct AddedSolid {
    pub handle: u32,
    pub name: String,
    pub face_names: Vec<(u64, String)>,
    /// Edge names propagated/authored on the solid. Present so edge-selecting
    /// features (fillet/chamfer) can resolve "the edge of the extrude above"
    /// against the scene-map — the pinned example in contract rule 1.
    pub edge_names: Vec<(u64, String)>,
    /// CONTAINER groups: `(container_name, member face NAMES)`. A profile-swept
    /// feature registers the un-keyed name of each of its per-loop face families
    /// here (`{cap_base}_START` -> every per-loop START cap), so a reference
    /// stored before per-loop naming still resolves. See [`SceneMap::face_groups`].
    ///
    /// Members are NAMES, not `(handle, id)` refs, and are resolved at lookup
    /// time. Name fidelity carries a face through a later boolean or dressup, so
    /// a group registered by the extrude keeps naming the right faces after the
    /// solid is consumed and re-registered by something downstream — which a
    /// captured handle would not survive.
    #[serde(default)]
    pub face_groups: Vec<(String, Vec<String>)>,
    /// The same, for the derived edge names that embed those face names.
    #[serde(default)]
    pub edge_groups: Vec<(String, Vec<String>)>,
}

/// The output of one feature execution.
/// A named world point a feature published (a SKETCH publishes every solved
/// point as `{sketchId}:P{pid}`; a spline its anchors, a helix its ends).
/// `construction` carries the sketch point's own flag: a construction point (the
/// sketcher's ◐ toggle, or a materialized external reference) still resolves by
/// name — a helix may start at one — but it is NOT model geometry, so a placement
/// consumer (the hole) skips it exactly as the profile skips construction lines.
/// Serialized because the render-side build report carries it across the worker
/// boundary.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ScenePoint {
    pub position: Vec3,
    pub construction: bool,
}

impl ScenePoint {
    /// A model point (the default for every non-sketch publisher).
    pub fn model(position: Vec3) -> Self {
        Self { position, construction: false }
    }
}

/// What the sketch editor needs of a curved face's unrolled chart: the face's
/// carrier, its sense and the chart anchor (so the editor rebuilds the same
/// [`brep_geometry::FaceMap`] to show the sketch on the face as it is drawn),
/// and the face's boundary in chart coordinates.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct FaceChart {
    pub surface: crate::NurbsSurface,
    pub same_sense: bool,
    pub anchor: brep_geometry::FaceMapAnchor,
    /// Each boundary loop of the face as a chart polyline, unwrapped so it is
    /// continuous across the chart's period (a full turn's loop spans one
    /// period). Edges that are the face's own seam are left out here and
    /// listed in `seams`.
    pub boundary: Vec<Vec<[f64; 2]>>,
    /// The face's seam edges (an edge used twice by the face, the cut of a
    /// full turn), as chart polylines at both of their uses.
    pub seams: Vec<Vec<[f64; 2]>>,
}

#[derive(Debug, Clone, Serialize)]
pub struct FeatureResult {
    #[serde(default, rename = "persistentData", skip_serializing_if = "Option::is_none")]
    pub persistent_data: Option<serde_json::Value>,
    pub id: String,
    pub feature_type: String,
    pub added: Vec<AddedSolid>,
    /// Names of prior solids this feature consumed/superseded (removed from the
    /// scene-map; their handles are freed by the loop).
    pub removed: Vec<String>,
    /// Set on a hard failure. `execute_history` records it and HALTS the
    /// remaining features (mirrors the abort-on-error loop). Never a panic.
    pub error: Option<String>,
    /// The TYPED refusal behind `error`, when the producer that refused minted
    /// one (`KernelRefusal`: a closed class, the stage, the same text). `error`
    /// is always that refusal's message verbatim, so a consumer that only
    /// reads text sees nothing new; one that dispatches on the class reads it
    /// here. `None` on success and on a refusal from a producer that still
    /// returns text.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub refusal: Option<KernelRefusal>,
    /// What a SUCCESSFUL feature did with what it was asked, when that is not
    /// "everything, exactly": the references it applied and the ones it
    /// rejected, each with why. `None` on a refusal and on a feature that did
    /// everything it was asked. A feature that proceeds on the subset of its
    /// selection that resolved says so HERE, typed, instead of only in
    /// `unresolved` (which stays populated for the rename hint). This is a
    /// success stating what it did, not a refusal carrying a partial result —
    /// the payload the 2026-09-11 survey rejected.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub fulfilment: Option<Fulfilment>,
    /// Which named motion STEP of a feature refused: Transform Face records
    /// `"rotation"` or `"translation"` (`features::transform_face::REFUSED_STEP_*`)
    /// for a refusal from either motion, alone or in rotate-then-translate.
    /// `None` for every other result, including a Transform Face refused before
    /// any motion ran. The refusal's class is the step's own; this says which
    /// step it was, which no class can. Additive: absent when `None`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub refused_step: Option<String>,
    /// The solid a no-target boolean ran into: the part's ONLY solid, which a
    /// feature whose `boolean.operation` is UNION/SUBTRACT/INTERSECT with no
    /// `targets` uses as if the user had picked it (owner 2026-11-07;
    /// `features::common::implicit_boolean_target`). Decided at every
    /// evaluation and never written into the document, so the document stays
    /// "auto" and follows a rename. `None` for every result that booleaned an
    /// explicit target, or none. The feature panel shows it as `Auto: <name>`.
    /// Additive: absent when `None`.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub boolean_auto_target: Option<String>,
    /// The feature made nothing because a feature is SUPPRESSED: its own id
    /// when its `suppress` field holds, else the FIRST suppressed feature whose
    /// outputs it was given (it passed through empty, and so did every
    /// feature between). `None` for a feature that ran. Not an error and no
    /// halt: the history goes on without it. Additive: absent when `None`.
    #[serde(default, rename = "suppressedBy", skip_serializing_if = "Option::is_none")]
    pub suppressed_by: Option<String>,
    /// `reference_selection` names this feature could not resolve against the
    /// scene-map. NOT an error/halt — the caller runs a snapshot-repair pass and
    /// re-dispatches (migration-plan Stage 5 gate).
    pub unresolved: Vec<String>,
    /// What the kernel REPAIRED while building this feature, in the words of the
    /// repair that made it. A repair changes the answer the lane returns — the
    /// self-crossing fixer drops material and re-trims its neighbours — so it is
    /// never silent: the feature that ran it says so here, and the case gate
    /// records it per case. Empty on every feature that repaired nothing, which
    /// is nearly all of them.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub notes: Vec<String>,
    /// The subset of notes about failed nested rebuilds that must follow
    /// the recovered geometry into an enclosing part snapshot.
    #[serde(skip)]
    pub(crate) snapshot_warnings: Vec<String>,
    /// MEASURED approximations a SUCCESSFUL result carries
    /// ([`crate::Approximation`]): the result stands, and each entry says by
    /// how much and why it is not exact — today, an imported body whose shell
    /// closes over the pcurve fit bar (`import.shell_closure`), with the bound
    /// that puts on its volume. Distinct from `notes` (a REPAIR changed the
    /// answer), from `fulfilment` (what was done of what was asked) and from
    /// `refusal` (the result does not stand). The case runner records them per
    /// feature and will not read a volume oracle as `correct` inside the bound.
    /// Empty on nearly every feature.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub approximations: Vec<crate::Approximation>,
    /// True when this result was REPLAYED from the incremental history cache (the
    /// feature and everything it references are unchanged since the last run).
    /// The handles are the same resident solids — the caller can skip re-tessellation.
    pub reused: bool,
    /// Sketch profiles this feature produced (a SKETCH feature emits one under
    /// its name; solid features emit none). INTERNAL side-channel: `#[serde(skip)]`
    /// so it never crosses the wasm boundary to the caller — `SceneMap::apply` ingests it
    /// into `scene.profiles` for downstream profile-consumers (extrude/revolve/…).
    #[serde(skip)]
    pub profiles: Vec<(String, SketchProfile)>,
    /// Named plane frames this feature produced (DATUM emits three, PLANE one).
    /// Same INTERNAL `#[serde(skip)]` side-channel — ingested into `scene.frames`
    /// so a later SKETCH can resolve its plane by name, fully headless.
    #[serde(skip)]
    pub frames: Vec<(String, Frame)>,
    /// The unrolled chart a sketch on a curved face is drawn on, under the
    /// sketch id ([`FaceChart`]). Same INTERNAL `#[serde(skip)]` side-channel:
    /// the editor draws the face's boundary in the chart and the live sketch
    /// mapped onto the face from it. Empty for every other feature.
    #[serde(skip)]
    pub face_charts: Vec<(String, FaceChart)>,
    /// Named axis lines this feature produced (a SKETCH emits one per line
    /// geometry). Same INTERNAL `#[serde(skip)]` side-channel — ingested into
    /// `scene.axes` so a later revolve/sweep can resolve its axis by name.
    #[serde(skip)]
    pub axes: Vec<(String, Axis)>,
    /// Named path chains this feature produced (a SKETCH publishes its ordered
    /// open/closed geometry chain). Same INTERNAL `#[serde(skip)]` side-channel —
    /// ingested into `scene.paths` for sweep/path_sweep/rib trajectory resolution.
    #[serde(skip)]
    pub paths: Vec<(String, Vec<NurbsCurve>)>,
    /// The SOURCE NAME of each curve in a published path chain, parallel to the
    /// matching [`Self::paths`] entry (`{sketchId}:G{gid}` for a sketch segment,
    /// `None` for a curve with no name behind it). Same INTERNAL `#[serde(skip)]`
    /// side-channel — ingested into `scene.path_segment_names` so a multi-segment
    /// consumer (the SWEEP) can name the geometry each PATH SEGMENT built after
    /// that segment, instead of after its position in the chain.
    #[serde(skip)]
    pub path_segment_names: Vec<(String, Vec<Option<String>>)>,
    /// A label for a published path, said in a later feature's message: a
    /// SKETCH labels each glyph curve of its text with the letter it outlines
    /// (`{id}:G{gid}` → "the letter 'R' (2nd character of \"…\")"). Same
    /// INTERNAL `#[serde(skip)]` side-channel, ingested into
    /// `scene.path_labels`; it changes no geometry and no name.
    #[serde(skip)]
    pub path_labels: Vec<(String, String)>,
    /// Resolved source seam for a weld, independent of input selection order.
    /// Internal placement metadata; never changes published path segment names.
    #[serde(skip)]
    pub weld_source_seam: Option<String>,
    #[serde(skip)]
    pub member_cut: Option<MemberCut>,
    #[serde(skip)]
    pub member_bend: Option<MemberBend>,
    #[serde(skip)]
    pub member_bend_rows: Vec<MemberBend>,
    /// Solved display face names for each directed bend path in this feature.
    #[serde(skip)]
    pub member_bend_faces: std::collections::BTreeMap<String, Vec<String>>,
    /// Sum of authored root stretches that actually produced bead solids.
    #[serde(skip)]
    pub deposited_length: Option<f64>,
    #[serde(skip)]
    pub fillet_joint: Option<FilletJoint>,
    /// Complete verified run set in side and interval order. Empty on any fallback.
    #[serde(skip)]
    pub fillet_runs: Vec<FilletRun>,
    /// Verified tack stretches for a tack-first assembly job.
    #[serde(skip)]
    pub tack_runs: Vec<FilletRun>,
    /// Accepted cross section from a groove fill. Never reconstructed from its box.
    #[serde(skip)]
    pub groove_fill: Option<GrooveFill>,
    /// A verified pair of deposits approached from opposite sides.
    #[serde(skip)]
    pub double_groove_fill: Option<DoubleGrooveFill>,
    /// Verified circular root and start section from an active pipe bead.
    #[serde(skip)]
    pub circumferential_groove: Option<CircumferentialGroove>,
    /// Each replaced pipe and prior ring weld whose opposite bevel stays intact.
    #[serde(skip)]
    pub preserved_circumferential_supports: Vec<(String, String)>,
    /// Assembly-local backing witnesses from a groove eligible for a second preparation.
    #[serde(skip)]
    groove_preparations: Vec<(String, Arc<features::weld::groove::Backing>)>,
    /// Unsupported CAM geometry does not invalidate an otherwise sound bead.
    #[serde(skip)]
    pub weld_path_limit: Option<String>,
    /// Resident source selected for a custom weld, separate from generated beads.
    #[serde(skip)]
    pub weld_custom_filler: Option<String>,
    /// The solids whose faces a fitted weld bead was fitted to. Internal: the
    /// post-solve pass rebuilds the weld when they no longer move together.
    #[serde(skip)]
    pub weld_joint_solids: Vec<String>,
    /// The SCREW AXIS of each curve in a published path chain, parallel to the
    /// matching [`Self::paths`] entry: `Some` for a curve its builder KNOWS is a
    /// helix about that axis (the HELIX feature), `None` for everything else.
    /// Same INTERNAL `#[serde(skip)]` side-channel — ingested into
    /// `scene.path_segment_axes` so the SWEEP's `pathAlign` can carry a profile by
    /// the helix's own screw motion rather than by a rotation-minimizing frame,
    /// which rolls away from it by the helix's integrated torsion.
    #[serde(skip)]
    pub path_segment_axes: Vec<(String, Vec<Option<Axis>>)>,
    /// Named world points this feature produced (a SKETCH publishes every point
    /// as `{sketchId}:P{pid}`, construction flag included — see [`ScenePoint`]).
    /// Same side-channel — ingested into `scene.points` for hole-center /
    /// placement resolution and drawn by the committed-sketch display.
    #[serde(skip)]
    pub points: Vec<(String, ScenePoint)>,
    /// Harness ports this feature produced (a PORT feature emits one under its
    /// id). Same INTERNAL `#[serde(skip)]` side-channel — ingested into
    /// `scene.ports` for spline attachments and the wire-harness tail.
    #[serde(skip)]
    pub ports: Vec<(String, PortRecord)>,
    /// Component records this feature produced (an ACOMP feature emits one per
    /// instance; its members ride `added` like any solids). Same INTERNAL
    /// `#[serde(skip)]` side-channel — ingested into `scene.components` so the
    /// component surface (`component.rs`) resolves against the live scene.
    #[serde(skip)]
    pub components: Vec<ComponentRecord>,
    /// Former solid names this feature's result still answers to, as
    /// `(legacy, canonical)`: [`SceneMap::resolve_solid`] reads `legacy` as
    /// the resident solid named `canonical`. An Offset Shell that replaces
    /// its source keeps the source's name (since 2026-11-07); a
    /// document saved before that names the shell `{target}_{featureId}` in
    /// later features, and the alias keeps every such reference resolving.
    /// Same INTERNAL `#[serde(skip)]` side-channel; a produced name, so it
    /// versions like one for the history cache.
    #[serde(skip)]
    pub solid_aliases: Vec<(String, String)>,
    /// Solids this feature did not make but counts among its outputs for a
    /// live feature reference ([`FEATURE_REF_PREFIX`]): a NONE pattern's
    /// sources, which stay in the scene beside their copies. Listed first,
    /// before `added`.
    #[serde(default, rename = "outputSources", skip_serializing_if = "Vec::is_empty")]
    pub output_sources: Vec<String>,
}

impl FeatureResult {
    /// An empty successful result (no solids, no error) — the shape a non-solid
    /// pass-through feature returns.
    pub fn empty(id: impl Into<String>, feature_type: impl Into<String>) -> Self {
        Self {
            persistent_data: None,
            id: id.into(),
            feature_type: feature_type.into(),
            added: Vec::new(),
            removed: Vec::new(),
            error: None,
            refusal: None,
            fulfilment: None,
            refused_step: None,
            boolean_auto_target: None,
            suppressed_by: None,
            unresolved: Vec::new(),
            notes: Vec::new(),
            snapshot_warnings: Vec::new(),
            approximations: Vec::new(),
            reused: false,
            profiles: Vec::new(),
            frames: Vec::new(),
            face_charts: Vec::new(),
            axes: Vec::new(),
            paths: Vec::new(),
            path_segment_names: Vec::new(),
            path_labels: Vec::new(),
            weld_source_seam: None,
            member_cut: None,
            member_bend: None,
            member_bend_rows: Vec::new(),
            member_bend_faces: Default::default(),
            deposited_length: None,
            fillet_joint: None,
            fillet_runs: Vec::new(),
            tack_runs: Vec::new(),
            groove_fill: None,
            double_groove_fill: None,
            circumferential_groove: None,
            preserved_circumferential_supports: Vec::new(),
            groove_preparations: Vec::new(),
            weld_path_limit: None,
            weld_custom_filler: None,
            weld_joint_solids: Vec::new(),
            path_segment_axes: Vec::new(),
            points: Vec::new(),
            ports: Vec::new(),
            components: Vec::new(),
            solid_aliases: Vec::new(),
            output_sources: Vec::new(),
        }
    }

    /// A hard failure. Halts the history loop.
    pub fn error(
        id: impl Into<String>,
        feature_type: impl Into<String>,
        message: impl Into<String>,
    ) -> Self {
        Self::refuse(id, feature_type, message.into())
    }

    /// The feature proceeded on the references that resolved and skipped the
    /// ones in `unresolved`: record that as a typed partial fulfilment.
    /// `requested` is the selection as the document names it; `applied` is
    /// what remains after the misses. Nothing is recorded when every reference
    /// resolved. Call it at the point the feature DECIDES to proceed, not at
    /// resolution: a feature that no-ops or refuses on a miss has no partial.
    pub fn note_partial_resolution(&mut self, requested: &[String]) {
        self.note_lost_references(requested, &self.unresolved.clone(), "");
    }

    /// [`Self::note_partial_resolution`] for a feature that could do nothing at
    /// all without the references it lost: nothing counts as applied.
    pub fn note_did_nothing(&mut self, requested: &[String]) {
        self.note_nothing_done(requested, ", so the feature did nothing");
    }

    /// [`Self::note_did_nothing`] for a feature that would have made nothing
    /// with its lost references either.
    pub fn note_made_nothing(&mut self, requested: &[String]) {
        self.note_nothing_done(requested, ", and the feature did nothing");
    }

    fn note_nothing_done(&mut self, requested: &[String], consequence: &str) {
        self.note_lost_references(requested, &self.unresolved.clone(), consequence);
        if let Some(fulfilment) = self.fulfilment.as_mut().filter(|fulfilment| fulfilment.is_partial()) {
            fulfilment.applied.clear();
        }
    }

    /// [`Self::note_partial_resolution`] for the names in `lost`, with what
    /// follows (", so the body stands alone") said once, after the last one.
    pub fn note_lost_references(&mut self, requested: &[String], lost: &[String], consequence: &str) {
        if lost.is_empty() {
            return;
        }
        let applied: Vec<String> = requested
            .iter()
            .filter(|name| !lost.contains(name))
            .cloned()
            .collect();
        let mut rejected: Vec<Rejected> = lost.iter().map(|name| Rejected::lost(name)).collect();
        if let Some(last) = rejected.last_mut() {
            last.reason.push_str(consequence);
        }
        self.fulfilment = Some(Fulfilment {
            requested: requested.to_vec(),
            applied,
            rejected,
            extended: Vec::new(),
            followed: Vec::new(),
        });
    }

    /// Take in what another part of the same feature could not do.
    pub fn add_fulfilment(&mut self, other: Option<Fulfilment>) {
        let Some(other) = other else { return };
        let own = self.fulfilment.get_or_insert_with(Fulfilment::default);
        own.requested.extend(other.requested);
        own.applied.extend(other.applied);
        own.rejected.extend(other.rejected);
        own.extended.extend(other.extended);
        own.followed.extend(other.followed);
    }

    /// A hard failure from either kind of producer: `error` carries the text
    /// (the refusal's own message, verbatim, when it is typed) and `refusal`
    /// the class and stage when there is one.
    pub fn refuse(
        id: impl Into<String>,
        feature_type: impl Into<String>,
        refusal: impl Into<FeatureRefusal>,
    ) -> Self {
        let mut result = Self::empty(id, feature_type);
        match refusal.into() {
            FeatureRefusal::Text(message) => result.error = Some(result.zero_length_named(message)),
            FeatureRefusal::Typed(mut refusal) => {
                refusal.message = result.zero_length_named(std::mem::take(&mut refusal.message));
                result.error = Some(refusal.message.clone());
                result.refusal = Some(refusal);
            }
        }
        result
    }

    /// A refusal whose text is a bare zero-length normalization, raised deep in a producer from
    /// a degenerate input, said in words a user can act on, naming the feature. The original text
    /// stays at the end as the detail, so a reader that looks for it still finds it. Any other
    /// text is returned as it was.
    fn zero_length_named(&self, message: String) -> String {
        const BARE: &str = "Vec3.normalized: zero-length vector";
        // Text named here once already (a weld's placement re-wraps its feature's error) stays so.
        if !message.contains(BARE) || message.contains("a direction it needs came out zero-length") {
            return message;
        }
        format!(
            "feature {} ({}): a direction it needs came out zero-length: two of its points coincide, \
             a vector it was given is zero, or a profile encloses no area (detail: {message})",
            self.id, self.feature_type
        )
    }

    /// A non-solid construction feature (datum/plane/sketch/spline/port/helix):
    /// a descriptor pass-through with no resident handle. The loop continues.
    pub fn pass_through(id: impl Into<String>, feature_type: impl Into<String>) -> Self {
        Self::empty(id, feature_type)
    }

    /// A solid-producing (or no-kernel) feature not yet ported to Rust. Halts the
    /// loop with a clear message — replaced when a fan-out agent implements the
    /// feature's `features/<feat>.rs`.
    pub fn not_yet_migrated(id: impl Into<String>, feature_type: impl Into<String>) -> Self {
        let feature_type = feature_type.into();
        let message = format!("feature type '{feature_type}' is not yet migrated to the Rust pipeline");
        Self::error(id, feature_type, message)
    }
}

/// The whole-history output.
#[derive(Debug, Clone, Serialize)]
pub struct HistoryResult {
    pub results: Vec<FeatureResult>,
    /// Per-feature wall-clock execution time `(feature id, milliseconds)` in run
    /// order — the lightweight timing surface the engine-native history tree's
    /// "N ms" readout consumes. A REUSED (cache-replayed) feature records `0.0`
    /// (its geometry was not re-executed this run). INTERNAL side-channel:
    /// `#[serde(skip)]` so it never changes the caller-facing `execute_history_json`
    /// shape; brep-render reads it natively via the re-exported struct.
    #[serde(skip)]
    pub timings: Vec<(String, f64)>,
    /// The wire-harness tail's routing report (`None` when the request carries
    /// no `wireHarness` block). INTERNAL side-channel like `timings`: never on
    /// the JSON ABI; brep-render ships it to the harness panel.
    #[serde(skip)]
    pub wire_harness: Option<wire_harness::WireHarnessReport>,
    /// The PMI tail's resolution of every view's annotations (`None` when the
    /// request carries no `pmi` block). INTERNAL side-channel like `timings`.
    #[serde(skip)]
    pub pmi: Option<pmi::PmiReport>,
    /// The ports tail's resolution of the declared-ports block (`None` when the
    /// document declares none). INTERNAL side-channel like `timings`: the tail
    /// is not a feature, so this is where its unresolved references and refused
    /// names surface.
    #[serde(skip)]
    pub ports: Option<ports::PortsReport>,
    /// The parts this run showed from a snapshot of another kernel build
    /// ([`HistoryRequest::defer_stale_parts`]); empty otherwise. INTERNAL
    /// side-channel like `timings`.
    #[serde(skip)]
    pub stale_parts: Vec<String>,
}

// ===========================================================================
// SceneMap — the live name -> handle/topology index maintained across the loop
// ===========================================================================

// `handle` + `face_id`/`edge_id` are the contract the caller (and edge-selecting
// fan-out features) read to resolve a selection to a resident topology entity.
#[allow(dead_code)]
#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
pub struct FaceRef {
    pub handle: u32,
    pub face_id: u64,
}

#[allow(dead_code)]
#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
pub struct EdgeRef {
    pub handle: u32,
    pub edge_id: u64,
}

/// A solved sketch's extracted profile, placed in 3D. Produced by the SKETCH
/// pipeline feature and consumed BY NAME by the profile-consumers (extrude,
/// revolve, loft, sweep, rib, sheet-metal tab/contour-flange) — the exact-BREP
/// replacement for the old "marshal the resolved curves into `inputParams`".
///
/// The closed loops are grouped into disjoint REGIONS by even-odd containment
/// depth: a depth-EVEN loop is a region's OUTER boundary, a depth-ODD loop is a
/// hole of the region whose outer directly contains it (so an island inside a
/// hole is its own region). Each region is `[outer, holes…]`; consumers build
/// one solid per region and UNION them — the established multi-region behavior.
/// The plane frame (`origin` + orthonormal `x_axis`/`y_axis`/`z_axis`) is resolved
/// LIVE in Rust from the sketch's plane reference (DATUM/PLANE feature frame or a
/// resident face), falling back to the persisted `basis`; the loop curves are
/// emitted in WORLD space via that frame, so `z_axis` is the natural extrude
/// direction / a revolve-plane hint.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct SketchProfile {
    pub origin: Vec3,
    pub x_axis: Vec3,
    pub y_axis: Vec3,
    pub z_axis: Vec3,
    /// Disjoint regions, each `[outer, holes…]` (containment-classified).
    pub regions: Vec<Vec<ProfileLoop>>,
}

/// One closed boundary of a [`SketchProfile`]: head-to-tail world-space curves plus
/// the per-curve source edge name (`{sketchId}:G{gid}`, parallel to `curves`). The
/// profile-consumers stamp sidewall names from `edge_names` (extrude → `{name}_E`).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct ProfileLoop {
    pub curves: Vec<NurbsCurve>,
    pub edge_names: Vec<Option<String>>,
    /// The loop's STABLE identity within its source sketch (see the sketch
    /// feature's `loop_ids`), persisted per edge in `persistentData.sketch` and
    /// resilient to adding/removing edges. The profile-swept features embed it in
    /// their per-loop cap and hole-wall names, so those names no longer move when
    /// a DIFFERENT loop is added or removed. `None` for a loop with no numeric
    /// geometry id behind it (a FACE profile, or a hand-built test profile) —
    /// [`ProfileLoop::key`] then falls back to the loop's own edge names.
    #[serde(default)]
    pub loop_id: Option<u64>,
}

impl ProfileLoop {
    /// This loop's naming KEY — the token the profile-swept features embed in the
    /// faces they build from it (`{cap_base}:{key}_START`, `{id}:HOLE:{key}`).
    ///
    /// `L{loop_id}` for a sketch loop. `None` when the loop has no identity to key
    /// on, and the caller keeps its previous un-keyed spelling: a FACE profile
    /// (always a single region — nothing to disambiguate, and its faces keep the
    /// names every saved model already stores) or a hand-built profile with no
    /// numeric geometry ids behind it.
    pub fn key(&self) -> Option<String> {
        self.loop_id.map(|id| format!("L{id}"))
    }
}

/// Annotate an UNRESOLVED reference with the name that replaced it, when the miss
/// looks like the per-loop naming change.
///
/// Per-loop cap/hole naming keyed names that used to be positional
/// (`{cap_base}_START` -> `{cap_base}:L4_START`, `{id}:HOLE:1` -> `{id}:HOLE:L9`).
/// Live models mostly do not need this — the CONTAINER groups keep the old
/// spelling resolvable — but a reference the containers cannot cover (a positional
/// `X[1]` disambiguation from before the change, or a `{id}:HOLE:{n}` written
/// against a since-edited sketch) still misses, and a bare "unresolved" says
/// nothing about why. This turns the miss into the fix:
///
/// ```text
/// E4:S3:PROFILE_START[1] (renamed: E4:S3:PROFILE:L9_START)
/// ```
///
/// The candidates come from the live scene, so the hint is what the model
/// ACTUALLY built, not a guess.
pub fn annotate_rename(scene: &SceneMap, name: &str) -> String {
    let candidates = rename_candidates(scene, name);
    if candidates.is_empty() {
        return name.to_string();
    }
    format!("{name} (renamed: {})", candidates.join(", "))
}

/// What the model has today where a lost pick was: "these two faces have
/// `A|B[0]` today" for an edge `A|B[n]` whose two faces still meet, "today there
/// are `S:L0_END`, `S:L4_END`" for a cap or a hole wall. An edge is answered with
/// edges of its pair or not at all; a cap counted along the profile (`S_END_1`)
/// with every cap of that profile, none of which is known to be its successor,
/// so [`annotate_rename`] does not know this rule. For a refusal, which is
/// worked out anew on every run: a result that stands is replayed from the
/// cache, and would name the edges of an older model. Which one was meant is the
/// user's to say: the last edge left between two faces need not be the one that
/// was picked.
pub(crate) fn candidates_of_today(scene: &SceneMap, name: &str) -> Option<String> {
    if name.contains('|') {
        let edges = edges_of_the_pair(scene, name);
        return (!edges.is_empty()).then(|| format!("these two faces have {} today", listed(&edges)));
    }
    let uncounted = match name.rsplit_once('_') {
        Some((cap, count))
            if (cap.ends_with("_START") || cap.ends_with("_END"))
                && !count.is_empty()
                && count.bytes().all(|b| b.is_ascii_digit()) =>
        {
            cap
        }
        _ => name,
    };
    let faces = rename_candidates(scene, uncounted);
    let verb = if faces.len() == 1 { "is" } else { "are" };
    (!faces.is_empty()).then(|| format!("today there {verb} {}", listed(&faces)))
}

/// The first four names in backticks, and how many more there are.
fn listed(names: &[String]) -> String {
    const LISTED: usize = 4;
    let shown: Vec<String> = names.iter().take(LISTED).map(|name| format!("`{name}`")).collect();
    match names.len().saturating_sub(LISTED) {
        0 => shown.join(", "),
        more => format!("{} and {more} more", shown.join(", ")),
    }
}

/// The edges the two faces of `A|B[n]` have today, by number.
fn edges_of_the_pair(scene: &SceneMap, name: &str) -> Vec<String> {
    let Some(pair) = crate::edge_name_pair(name) else { return Vec::new() };
    let number = |edge: &str| edge[pair.len() + 1..edge.len() - 1].parse::<usize>().ok();
    let mut today: Vec<(usize, &String)> = scene
        .edges
        .keys()
        .filter(|edge| crate::edge_name_pair(edge) == Some(pair))
        .filter_map(|edge| Some((number(edge)?, edge)))
        .collect();
    today.sort();
    today.into_iter().map(|(_, edge)| edge.clone()).collect()
}

/// The keyed names that plausibly replaced `name`. A stale reference differs from
/// its replacement only by the inserted loop key, so a candidate is any live face
/// name that matches once the key is accounted for — `{stem}:{key}_START` for a
/// cap, `{id}:HOLE:{key}` for a hole wall. A trailing positional `[n]` (the old
/// duplicate-name disambiguation, the very thing this change removes) is stripped
/// before matching.
fn rename_candidates(scene: &SceneMap, name: &str) -> Vec<String> {
    let stale = name.rsplit_once('[').map_or(name, |(head, tail)| {
        if tail.ends_with(']') && tail[..tail.len() - 1].chars().all(|c| c.is_ascii_digit()) {
            head
        } else {
            name
        }
    });
    // Cap: `{stem}_START` / `{stem}_END` -> `{stem}:{key}_START` / `_END`.
    let cap = ["_START", "_END"]
        .into_iter()
        .find_map(|suffix| stale.strip_suffix(suffix).map(|stem| (stem.to_string(), suffix)));
    // Hole wall: `{id}:HOLE:{anything}` -> `{id}:HOLE:{key}`.
    let hole = stale
        .rsplit_once(":HOLE:")
        .map(|(owner, _)| format!("{owner}:HOLE:"));

    let mut candidates: Vec<String> = scene
        .faces
        .keys()
        .filter(|live| {
            if let Some((stem, suffix)) = &cap {
                if let Some(rest) = live.strip_prefix(stem.as_str()) {
                    // Exactly `:{key}` was inserted before the suffix.
                    return rest.starts_with(':')
                        && rest.ends_with(suffix)
                        && rest.len() > suffix.len() + 1
                        && !rest[1..rest.len() - suffix.len()].contains(':');
                }
            }
            if let Some(prefix) = &hole {
                return live.starts_with(prefix.as_str()) && live.as_str() != stale;
            }
            false
        })
        .cloned()
        .collect();
    candidates.sort();
    candidates
}

/// An orthonormal placement frame — a named plane (DATUM/PLANE feature) or a
/// resolved sketch plane. `z_axis` is the plane normal.
#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
pub struct Frame {
    pub origin: Vec3,
    pub x_axis: Vec3,
    pub y_axis: Vec3,
    pub z_axis: Vec3,
}

impl Frame {
    /// Derive an orthonormal frame from an origin + plane normal via the worldUp
    /// convention, the
    /// SINGLE source of truth for how a sketch/plane reference becomes in-plane
    /// axes: `refUp = |n·(0,1,0)| > 0.9 ? (1,0,0) : (0,1,0)`;
    /// `x = norm(refUp × n)`; `y = norm(n × x)`; `z = n`. The referenced object's
    /// own x/y are intentionally ignored — only its (origin, normal) matter.
    pub fn from_origin_normal(origin: Vec3, normal: Vec3) -> Result<Self, String> {
        let z_axis = normal.normalized()?;
        let world_up = Vec3::new(0.0, 1.0, 0.0);
        let ref_up = if z_axis.dot(world_up).abs() > 0.9 {
            Vec3::new(1.0, 0.0, 0.0)
        } else {
            world_up
        };
        let x_axis = ref_up.cross(z_axis).normalized()?;
        let y_axis = z_axis.cross(x_axis).normalized()?;
        Ok(Frame {
            origin,
            x_axis,
            y_axis,
            z_axis,
        })
    }

    /// Derive an orthonormal frame whose **x_axis** is `direction` — the frame a
    /// connection point's placement is an offset in (its seat, `ports::seat_of`).
    ///
    /// A connection point's direction is its rotation applied to **+X** (the
    /// convention every feature transform reads), so the frame that seats one
    /// must carry the direction on X, not on Z. Rather than invent a second
    /// worldUp rule this is the CYCLIC RELABEL of [`Self::from_origin_normal`]'s
    /// triad — x = z', y = x', z = y' — which is still right-handed and keeps
    /// ONE convention for how a direction becomes a basis. A sketch on the
    /// point's published frame and the point's own offset axes therefore agree
    /// by construction: they are the same three vectors, named round.
    pub fn from_origin_direction(origin: Vec3, direction: Vec3) -> Result<Self, String> {
        let normal = Self::from_origin_normal(origin, direction)?;
        Ok(Frame {
            origin,
            x_axis: normal.z_axis,
            y_axis: normal.x_axis,
            z_axis: normal.y_axis,
        })
    }

    /// Map a plane-local `(u, v)` into world space: `origin + u·x + v·y`.
    pub fn to_3d(&self, u: f64, v: f64) -> Vec3 {
        self.origin
            .add(self.x_axis.scale(u))
            .add(self.y_axis.scale(v))
    }
}

/// A named world-space line — a revolve/sweep axis. Published by SKETCH features
/// (every sketch line geometry, construction included) and resolvable from a
/// resident solid edge, so an `axis`/path reference resolves fully headless.
#[derive(Debug, Clone, Copy, serde::Serialize, serde::Deserialize)]
pub struct Axis {
    pub point: Vec3,
    pub direction: Vec3,
}

/// What a connection point is to the harness router: a cable END, or a
/// pass-through that joins spline paths into a network. Not a user param any
/// more - it is decided by WHICH producer made the record (a declared port
/// point is a termination, a WAYPOINT feature is a waypoint).
#[derive(Debug, Clone, Copy, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
#[serde(rename_all = "lowercase")]
pub enum PortKind {
    Termination,
    Waypoint,
}

/// One resolved connection point, keyed in [`SceneMap::ports`] by its ADDRESS
/// (`J1.VCC`, `ACOMP3:J1.VCC` once placed - see `ports.rs`). Published by the
/// ports tail, by the WAYPOINT feature (under its own feature id) and by an
/// ACOMP re-publishing a placed part's points.
///
/// `direction` is the unit vector a wire leaves along on side **A**; side **B**
/// is its negation. `extension` is the straight run a wire keeps from `point`
/// before it may bend (a spline anchor attached here takes it as its
/// forward/backward distance) and `display_length` the length of the drawn
/// line.
///
/// `port_name` / `point_name` / `purpose` stay PART-LOCAL through every
/// namespacing: a placed part's point is still point `VCC` of port `J1`
/// whatever occurrence chain its address carries. That is what a pin binds to.
/// A WAYPOINT carries an empty `port_name` and `purpose`, and its own name as
/// `point_name`.
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct PortRecord {
    pub point: Vec3,
    pub direction: Vec3,
    pub kind: PortKind,
    pub extension: f64,
    pub display_length: f64,
    #[serde(default, rename = "portName")]
    pub port_name: String,
    #[serde(default, rename = "pointName")]
    pub point_name: String,
    #[serde(default)]
    pub purpose: String,
}

impl PortRecord {
    /// The PART-LOCAL address of this point (`J1.VCC`), or just the name for a
    /// WAYPOINT, which belongs to no port. The occurrence chain is the map key's
    /// business, not the record's.
    pub fn local_address(&self) -> String {
        if self.port_name.is_empty() {
            self.point_name.clone()
        } else {
            ports::address(&self.port_name, &self.point_name)
        }
    }

    /// The direction a wire leaves this port along on `side` (`A` = the port
    /// direction, `B` = its negation).
    pub fn side_direction(&self, side: wire_harness::PortSide) -> Vec3 {
        match side {
            wire_harness::PortSide::A => self.direction,
            wire_harness::PortSide::B => self.direction.scale(-1.0),
        }
    }
}

/// The live scene-map. Exact-match resolution only (contract rule 1).
#[derive(Debug, Clone, Default, serde::Serialize, serde::Deserialize)]
pub struct SceneMap {
    pub solids: HashMap<String, u32>,
    /// Each solid name a feature removed while adding no solid (a Boolean
    /// that left nothing) -> that feature. A later reference to such a name
    /// is refused by name (`emptied_reference`), unless the referencing
    /// feature takes an emptied operand as the empty set
    /// (`features::common::empty_operands_as_empty_set`).
    #[serde(default)]
    pub emptied: HashMap<String, String>,
    pub faces: HashMap<String, FaceRef>,
    pub edges: HashMap<String, EdgeRef>,
    /// CONTAINER name -> the faces it stands for. A profile-swept feature names
    /// each of its per-loop caps individually (`{cap_base}:L{loopId}_START`) and
    /// registers the un-keyed `{cap_base}_START` here as the name of the whole
    /// sketch container — every cap the feature made. So the name a model saved
    /// before per-loop naming still resolves, and still means the right thing:
    /// the one cap on a single-loop sketch, all of them on a multi-loop one.
    pub face_groups: HashMap<String, Vec<String>>,
    /// CONTAINER name -> the edges it stands for. The derived edge-name
    /// convention embeds face names (`{faceA}|{faceB}[n]`), so keying the caps
    /// renamed every cap-adjacent edge too; this holds the container-name
    /// spelling of each such edge for the same reason [`Self::face_groups`] does.
    pub edge_groups: HashMap<String, Vec<String>>,
    /// Sketch name -> its extracted profile. Populated by SKETCH features; read by
    /// profile-consumers via [`SceneMap::resolve_profile`].
    pub profiles: HashMap<String, SketchProfile>,
    /// Plane name -> its frame. Populated by DATUM/PLANE features; read by SKETCH
    /// (and PLANE datum-refs) via [`SceneMap::resolve_frame`] for headless plane
    /// resolution (fully headless).
    pub frames: HashMap<String, Frame>,
    /// Axis name -> its world line. Populated by SKETCH line geometries; read by
    /// revolve/sweep via [`SceneMap::resolve_axis`].
    pub axes: HashMap<String, Axis>,
    /// Path name -> its ordered world curve chain (open or closed). Populated by
    /// SKETCH features; read by sweep/path_sweep/rib via [`SceneMap::resolve_path`].
    pub paths: HashMap<String, Vec<NurbsCurve>>,
    /// Path name -> the SOURCE NAME of each curve in its chain, parallel to the
    /// [`Self::paths`] entry of the same name. Populated by SKETCH features; read
    /// by the SWEEP via [`SceneMap::resolve_path_segment_names`] so the faces one
    /// path SEGMENT builds carry that segment's name rather than its position.
    pub path_segment_names: HashMap<String, Vec<Option<String>>>,
    /// Path name -> a label for messages (a text glyph curve's letter; see
    /// [`FeatureResult::path_labels`]). Read by EMBOSS to name the letter a
    /// refusal is about.
    #[serde(default)]
    pub path_labels: HashMap<String, String>,
    /// Path name -> the SCREW AXIS of each curve in its chain (`Some` for a
    /// helix), parallel to the [`Self::paths`] entry of the same name. Populated
    /// by HELIX features; read by the SWEEP via
    /// [`SceneMap::resolve_path_segment_axes`].
    pub path_segment_axes: HashMap<String, Vec<Option<Axis>>>,
    /// Point name -> its world position + construction flag. Populated by SKETCH
    /// features (`{sketchId}:P{pid}`), splines and helices; read by hole placement
    /// via [`SceneMap::model_points_with_prefix`] and by name via
    /// [`SceneMap::resolve_point`].
    pub points: HashMap<String, ScenePoint>,
    /// Connection-point ADDRESS -> its record. Populated by the ports tail
    /// (the document's declared points), by WAYPOINT features and by ACOMP
    /// (a placed part's points, namespaced and posed); read by SPLINE
    /// attachments ([`SceneMap::resolve_port`]) and by the wire-harness tail,
    /// which builds its sided routing graph from it.
    pub ports: HashMap<String, PortRecord>,
    /// Owning feature id -> component record (assemblies). Populated by ACOMP
    /// features via the `components` side-channel; the whole component API
    /// surface (`resolve_component` / `owning_component` / the fence predicate)
    /// lives in component.rs. Empty in every componentless scene — nothing in
    /// the ordinary modeling path reads or writes it.
    pub components: component::ComponentMap,
    /// The occurrences of FLEXIBLE sub-assembly instances (`ACOMP1:ACOMP2`),
    /// registered by the constraint run (`assembly::flexible`) as bodies the
    /// solver moves individually. Not components: the tree and BOM never see
    /// them; their solids stay members of the placing instance too.
    pub occurrences: component::ComponentMap,
    /// The component ids this run's names may be namespaced by, level by level
    /// (`component::component_namespace_of`); empty outside a history run,
    /// where only the `ACOMP<n>` shape is read.
    #[serde(skip)]
    pub namespace: crate::ComponentNamespace,
    /// Naming-contract guard (accumulated across `SceneMap::apply` calls): one
    /// message per detected cross-solid name COLLISION — an added solid's face /
    /// edge name that already maps to a DIFFERENT still-resident solid. Two live
    /// solids must never share a face/edge name (the SceneMap is a global
    /// name → one-solid map). `execute_history` surfaces any collision introduced
    /// by a freshly-run feature as that feature's error, so the offending
    /// operation trips its own tests + shows an error in the app.
    pub name_collisions: Vec<String>,
    /// Legacy solid name -> the canonical resident name it stands for
    /// ([`FeatureResult::solid_aliases`]). A resident solid of the legacy
    /// name itself always wins; an alias whose canonical solid is consumed
    /// (removed and not re-added by the same result) is dropped.
    pub solid_aliases: HashMap<String, String>,
    /// Solid name -> the welds that prepared it, in order, each with the
    /// handle the name held before that weld (`Vec` = a chain: a part body
    /// two welds prepared one after the other). A groove weld in an assembly
    /// cuts its joint preparation into a COMPONENT MEMBER as an assembly-level
    /// result: the prepared body replaces the member under its name in this
    /// scene only, while the component (its record, its cache entry, every
    /// other instance and the part document) keeps the unprepared body, the
    /// chain's first `prior`. Posing a member poses both bodies; a weld
    /// withdrawn for a rebuild after the solve puts the name back on its
    /// `prior`, so the re-cut never cuts twice. Written as each feature's
    /// result is applied to the map.
    #[serde(default)]
    pub weld_prepared: HashMap<String, Vec<Preparation>>,
    /// Feature id -> the solids it made, in order (its `output_sources`, then
    /// its `added`). What a live feature reference (`@feature:<id>`, see
    /// [`FEATURE_REF_PREFIX`]) expands to, filtered to the names still in
    /// [`Self::solids`]. Written as each feature's result is applied.
    #[serde(default)]
    pub feature_outputs: HashMap<String, Vec<String>>,
}

/// A reference entry `@feature:<id>` (stored as that string, or as the object
/// `{"feature": "<id>"}`) stands for every solid feature `<id>` made, resolved
/// at each regenerate: a pattern whose count changes changes what it means.
pub const FEATURE_REF_PREFIX: &str = "@feature:";

/// The feature id of a live feature reference entry, if `name` is one.
pub fn feature_ref_id(name: &str) -> Option<&str> {
    name.trim().strip_prefix(FEATURE_REF_PREFIX).map(str::trim).filter(|id| !id.is_empty())
}

/// Every feature id a params value refers to by a live feature reference.
pub fn feature_ref_ids(value: &serde_json::Value, out: &mut Vec<String>) {
    match value {
        serde_json::Value::String(text) => {
            if let Some(id) = feature_ref_id(text) {
                out.push(id.to_string());
            }
        }
        serde_json::Value::Array(items) => items.iter().for_each(|item| feature_ref_ids(item, out)),
        serde_json::Value::Object(map) => {
            if let Some(id) = map.get("feature").and_then(serde_json::Value::as_str).filter(|id| !id.trim().is_empty()) {
                if map.len() == 1 {
                    out.push(id.trim().to_string());
                    return;
                }
            }
            map.values().for_each(|item| feature_ref_ids(item, out));
        }
        _ => {}
    }
}

/// One weld's preparation of a solid ([`SceneMap::weld_prepared`]).
#[derive(Debug, Clone, serde::Serialize, serde::Deserialize)]
pub struct Preparation {
    /// True for an assembly-local finishing cut after welding.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub machined: bool,
    /// The weld or finishing feature whose result replaced the solid.
    pub weld: String,
    /// The handle the name held before this weld: for a component member's
    /// first preparation, the component's own body (owned by its ACOMP entry).
    pub prior: u32,
    #[serde(skip)]
    groove: Option<Arc<features::weld::groove::Backing>>,
}

impl SceneMap {
    /// A shallow view of the nominal stock before in-context welds and cuts.
    /// The scene and its history cache continue to own the geometry handles.
    fn nominal_weld_stock(&self) -> Self {
        let mut nominal = self.clone();
        while let Some(weld) = nominal.weld_prepared.values().find_map(|chain| chain.last().map(|step| step.weld.clone())) {
            nominal.restore_prepared(&weld);
        }
        nominal
    }

    /// The weld that prepared a component member in context and the
    /// component's own (unprepared) handle; `None` for any other name.
    pub fn context_member(&self, name: &str) -> Option<&Preparation> {
        let member = self.owning_component(name).is_some_and(|record| record.solids.iter().any(|solid| solid == name));
        if !member { return None; }
        self.weld_prepared.get(name).and_then(|chain| chain.first())
    }

    /// Put every solid `weld` prepared (and is still the last to have
    /// prepared) back on the body it was cut from, with the face and edge
    /// names that body carries. The prepared handles are left to their owner
    /// (the weld's cache entry or result) to free.
    pub(crate) fn restore_prepared(&mut self, weld: &str) {
        let names: Vec<String> = self.weld_prepared.iter()
            .filter(|(_, chain)| chain.last().is_some_and(|last| last.weld == weld))
            .map(|(name, _)| name.clone()).collect();
        for name in names {
            let Some(chain) = self.weld_prepared.get_mut(&name) else { continue };
            let Some(link) = chain.pop() else { continue };
            if chain.is_empty() { self.weld_prepared.remove(&name); }
            if let Some(handle) = self.solids.remove(&name) {
                self.faces.retain(|_, face| face.handle != handle);
                self.edges.retain(|_, edge| edge.handle != handle);
            }
            let Ok(named) = crate::with_registered_solid_str(link.prior, |solid| Ok(features::common::added_as_named(solid, &name))) else { continue };
            let mut restore = FeatureResult::empty("", "");
            restore.added.push(AddedSolid { handle: link.prior, ..named });
            self.apply(&restore);
        }
    }

    /// Rewrite each `removed` name that spells a legacy solid alias (and no
    /// resident solid) to the canonical name it stands for, so an old
    /// document's boolean on `{target}_{featureId}` consumes the shell
    /// everywhere `removed` is read (this map, the render scene, the
    /// history cache's blast radius).
    pub(crate) fn canonical_removed(&self, result: &mut FeatureResult) {
        for name in &mut result.removed {
            if self.solids.contains_key(name.as_str()) {
                continue;
            }
            if let Some(canonical) = self.solid_aliases.get(name.as_str()) {
                *name = canonical.clone();
            }
        }
    }

    /// Resolve a solid name to its resident handle (exact match, then a
    /// legacy alias of a resident solid — [`Self::solid_aliases`]).
    /// The solids a live feature reference `@feature:<id>` stands for now:
    /// the feature's outputs still in the scene, in order. `None` when the
    /// name is not a feature reference or the feature made nothing yet.
    pub fn resolve_feature_ref(&self, name: &str) -> Option<Vec<(String, u32)>> {
        let id = feature_ref_id(name)?;
        let outputs = self.feature_outputs.get(id)?;
        Some(outputs.iter().filter_map(|output| self.resolve_solid(output).map(|handle| (output.clone(), handle))).collect())
    }

    pub fn resolve_solid(&self, name: &str) -> Option<u32> {
        self.solids.get(name).copied().or_else(|| {
            self.solid_aliases
                .get(name)
                .and_then(|canonical| self.solids.get(canonical))
                .copied()
        })
    }

    /// Resolve a face name to its `(handle, face_id)` (exact match).
    pub fn resolve_face(&self, name: &str) -> Option<FaceRef> {
        if let Some(face) = self.faces.get(name) {
            return Some(*face);
        }
        // A CONTAINER name holding exactly ONE face resolves to it. Not a scoring
        // heuristic (contract rule 1 stands): the container is a name the feature
        // registered deliberately, and a single member leaves nothing to choose
        // between. This is what keeps every reference in a model saved before
        // per-loop cap naming resolving unchanged — a single-loop sketch has one
        // cap, so its container has one member. A container with SEVERAL members
        // is ambiguous for a single-face consumer and stays unresolved; the
        // multi-face consumers take it through [`Self::resolve_face_group`].
        match self.resolve_face_group(name).as_slice() {
            [only] => Some(*only),
            _ => None,
        }
    }

    /// Every face a name stands for: the one exact match, else the members of the
    /// container by that name (possibly several). The multi-face resolution the
    /// selection-list consumers use — [`Self::resolve_face`] is its single-face
    /// sibling.
    pub fn resolve_face_group(&self, name: &str) -> Vec<FaceRef> {
        if let Some(face) = self.faces.get(name) {
            return vec![*face];
        }
        // Members are resolved NOW, so a member a later operation consumed simply
        // drops out instead of leaving a stale handle behind.
        self.face_groups
            .get(name)
            .map(|members| {
                members
                    .iter()
                    .filter_map(|member| self.faces.get(member).copied())
                    .collect()
            })
            .unwrap_or_default()
    }

    /// Every edge a name stands for — [`Self::resolve_face_group`] for edges.
    pub fn resolve_edge_group(&self, name: &str) -> Vec<EdgeRef> {
        if let Some(edge) = self.edges.get(name) {
            return vec![*edge];
        }
        if let Some(members) = self.edge_groups.get(name) {
            return members
                .iter()
                .filter_map(|member| self.edges.get(member).copied())
                .collect();
        }
        self.resolve_edge_reversed(name).into_iter().collect()
    }

    /// A topology edge named with its two faces the other way round: `B|A[n]`
    /// for the stamped `A|B[n]` ([`features::common::stamp_derived_edge_names`]
    /// sorts the pair, and numbers each sorted pair, so `[n]` carries over).
    /// Face names may themselves hold `|` (a blend face is named after its
    /// edge), so every split is tried, and the name resolves only when exactly
    /// one of them names a resident edge — never a guess between two.
    fn resolve_edge_reversed(&self, name: &str) -> Option<EdgeRef> {
        let (base, index) = match name.rfind('[') {
            Some(at) if name.ends_with(']') && name[at + 1..name.len() - 1].bytes().all(|b| b.is_ascii_digit()) => {
                (&name[..at], &name[at..])
            }
            _ => (name, ""),
        };
        let mut found: Option<EdgeRef> = None;
        for (at, _) in base.match_indices('|') {
            let (left, right) = (&base[..at], &base[at + 1..]);
            if left.is_empty() || right.is_empty() {
                continue;
            }
            if let Some(edge) = self.edges.get(&format!("{right}|{left}{index}")) {
                if found.is_some_and(|seen| (seen.handle, seen.edge_id) != (edge.handle, edge.edge_id)) {
                    return None;
                }
                found = Some(*edge);
            }
        }
        found
    }

    /// Resolve an edge name to its `(handle, edge_id)` (exact match). Contract
    /// surface for edge-selecting fan-out features (fillet/chamfer); no
    /// implemented feature consumes it yet.
    #[allow(dead_code)]
    pub fn resolve_edge(&self, name: &str) -> Option<EdgeRef> {
        if let Some(edge) = self.edges.get(name) {
            return Some(*edge);
        }
        // The [`Self::resolve_face`] rule for edges: derived edge names embed face
        // names, so keying the caps renamed every cap-adjacent edge too, and a
        // container holding exactly one edge resolves to it. This is what keeps a
        // stored projected-edge / axis / path reference working.
        match self.resolve_edge_group(name).as_slice() {
            [only] => Some(*only),
            _ => None,
        }
    }

    /// Resolve a profile reference name to the sketch profile it names, by THE
    /// sketch-name rule ([`sketch_alias_lookup`]): `{id}`, `{id}:PROFILE` and the
    /// display-sheet pick `{id}:FACE` all resolve to the one profile stored
    /// under `{id}`.
    pub fn resolve_profile(&self, name: &str) -> Option<&SketchProfile> {
        self.resolve_profile_named(name).map(|(_, profile)| profile)
    }

    /// [`Self::resolve_profile`] with the CANONICAL name the profile is stored
    /// under — what a consumer names caps by and consumes. One call, so the
    /// resolution and the canonical name can never disagree.
    pub fn resolve_profile_named<'a>(&'a self, name: &str) -> Option<(&'a str, &'a SketchProfile)> {
        let found = sketch_alias_lookup(&self.profiles, name);
        found
    }

    /// Resolve a named plane frame (exact match), for sketch/plane resolution.
    pub fn resolve_frame(&self, name: &str) -> Option<Frame> {
        self.frames.get(name).copied()
    }

    /// Resolve a named axis line (exact match), for revolve/sweep.
    pub fn resolve_axis(&self, name: &str) -> Option<Axis> {
        self.axes.get(name).copied()
    }

    /// Resolve a named path chain by THE sketch-name rule ([`sketch_alias_lookup`]),
    /// for sweep/path_sweep/rib trajectories.
    pub fn resolve_path(&self, name: &str) -> Option<&Vec<NurbsCurve>> {
        let found = sketch_alias_lookup(&self.paths, name);
        found.map(|(_, value)| value)
    }

    /// Every per-geometry path of the sketch `name` spells (`{sketch}:G{gid}`,
    /// one curve list per non-construction geometry, in geometry-id order), or
    /// `None` when `name` is not a sketch that publishes them. A whole-sketch
    /// path chain ([`SceneMap::resolve_path`]) holds only the sketch's longest
    /// open run, so a consumer that must take ALL of a sketch (the tube's
    /// sketch pick) reads these instead.
    pub fn resolve_sketch_geometry_paths(&self, name: &str) -> Option<Vec<(&str, &Vec<NurbsCurve>)>> {
        let (canonical, _) = sketch_alias_lookup(&self.paths, name)?;
        let prefix = format!("{canonical}:G");
        let mut found: Vec<(&str, &Vec<NurbsCurve>)> = self
            .paths
            .iter()
            .filter(|(key, _)| key.strip_prefix(prefix.as_str()).is_some_and(|rest| !rest.is_empty() && !rest.contains(':')))
            .map(|(key, value)| (key.as_str(), value))
            .collect();
        if found.is_empty() {
            return None;
        }
        found.sort_by(|a, b| {
            let id = |key: &str| key[prefix.len()..].parse::<u64>().ok();
            id(a.0).cmp(&id(b.0)).then_with(|| a.0.cmp(b.0))
        });
        Some(found)
    }

    /// The per-segment SOURCE NAMES of a named path chain, resolved exactly as
    /// [`SceneMap::resolve_path`] resolves the chain itself (so the two always
    /// answer for the same entry). `None` when the publisher named no segments —
    /// the caller then falls back to naming by the reference itself.
    pub fn resolve_path_segment_names(&self, name: &str) -> Option<&Vec<Option<String>>> {
        sketch_alias_lookup(&self.path_segment_names, name).map(|(_, value)| value)
    }

    /// The per-segment SCREW AXES of a named path chain, resolved exactly as
    /// [`SceneMap::resolve_path`] resolves the chain itself. `None` when the
    /// publisher recorded none — every segment is then an ordinary curve.
    pub fn resolve_path_segment_axes(&self, name: &str) -> Option<&Vec<Option<Axis>>> {
        sketch_alias_lookup(&self.path_segment_axes, name).map(|(_, value)| value)
    }

    /// Resolve a named world point (exact match), for hole/placement centers.
    /// Contract surface consumed by the spline/hole placement tests; kept as the
    /// documented point-resolution API even where no shipping feature reads it
    /// yet (mirrors `resolve_edge`).
    #[allow(dead_code)]
    pub fn resolve_point(&self, name: &str) -> Option<Vec3> {
        self.points.get(name).map(|point| point.position)
    }

    /// Resolve a connection point by its address (exact match).
    pub fn resolve_port(&self, name: &str) -> Option<&PortRecord> {
        self.ports.get(name)
    }

    /// Every MODEL (non-construction) point whose name starts with `prefix`, as
    /// `(name, position)` pairs in map order (the caller sorts). The scene-map
    /// indexes points by exact name only, so a consumer that wants "all the
    /// points of sketch S" prefix-scans `S:P` — safe because the prefix ends in
    /// `:P`, which another sketch id cannot spell into (`S1:P` never prefixes
    /// `S10:P…`). Construction points (the sketcher's ◐ toggle, materialized
    /// external references) are skipped: they constrain, they never model.
    pub fn model_points_with_prefix(&self, prefix: &str) -> Vec<(String, Vec3)> {
        self.points
            .iter()
            .filter(|(name, point)| name.starts_with(prefix) && !point.construction)
            .map(|(name, point)| (name.clone(), point.position))
            .collect()
    }

    /// Apply a feature's effect: removals first (a boolean result reuses a removed
    /// target's name), then additions. Removal only unmaps NAMES — it never frees
    /// the handle. Handles are owned by the incremental history cache (each by the
    /// entry of the feature that produced it) and die exactly when that entry is
    /// invalidated; freeing here would kill a clean upstream feature's cached
    /// solid the moment a downstream boolean consumed it.
    fn apply(&mut self, result: &FeatureResult) {
        note_emptied(result, &mut self.emptied);
        // A weld that removes a solid and adds it back under the same name
        // prepared it: remember the body it was cut from (once per weld, so a
        // re-applied posed result keeps it). Any other consumer of the name
        // ends its chain.
        let weld = features::weld::is_weld_type(&result.feature_type) || result.feature_type=="WELDMENT.CUT";
        for name in &result.removed {
            let replaced = result.added.iter().any(|added| &added.name == name);
            if weld && replaced {
                if let Some(&prior) = self.solids.get(name) {
                    let chain = self.weld_prepared.entry(name.clone()).or_default();
                    if chain.last().is_none_or(|last| last.weld != result.id) {
                        chain.push(Preparation {
                            weld: result.id.clone(), prior, machined: result.feature_type=="WELDMENT.CUT",
                            groove: result.groove_preparations.iter().find(|(body, _)| body == name)
                                .map(|(_, backing)| Arc::clone(backing)),
                        });
                    }
                }
            } else if !replaced {
                self.weld_prepared.remove(name);
            }
        }
        for name in &result.removed {
            // (A removal spelling a legacy alias was canonicalized when the
            // feature ran — `canonical_removed` — so every consumer of
            // `removed` sees the resident name.)
            if self.solids.contains_key(name)
                && !result.added.iter().any(|added| &added.name == name)
            {
                self.solid_aliases.retain(|_, canonical| canonical != name);
            }
            // A removed COMPONENT id drops the record and unmaps every member
            // solid (names only — handle ownership stays with the cache, same
            // as plain solid removal). Feature ids never collide with solid
            // names, so this is a no-op for every ordinary removal.
            if let Some(record) = self.components.remove(name) {
                let prefix = format!("{}:", record.id);
                self.occurrences.retain(|id, _| !id.starts_with(&prefix));
                for member in &record.solids {
                    self.weld_prepared.remove(member);
                    if let Some(handle) = self.solids.remove(member) {
                        self.faces.retain(|_, face| face.handle != handle);
                        self.edges.retain(|_, edge| edge.handle != handle);
                    }
                }
                // ...and the ports the part carried, with their entities.
                for port in &record.ports {
                    self.ports.remove(port);
                    self.axes.remove(port);
                    self.frames.remove(port);
                    self.points.remove(&format!("{port}:Base"));
                    self.paths.remove(&format!("{port}:PortLine"));
                }
            }
            if let Some(handle) = self.solids.remove(name) {
                // Purge the removed solid's face/edge entries (names only).
                self.faces.retain(|_, face| face.handle != handle);
                self.edges.retain(|_, edge| edge.handle != handle);
            }
            // A consumed sketch's PUBLISHED GEOMETRY (profile / axis / path / point)
            // is deliberately NOT purged here. Unlike a solid, one sketch can drive
            // several features — a later feature legitimately resolves the sketch's
            // axis or path even after another feature consumed its profile (see
            // `revolve::tests::extruded_face_then_revolve_face_profile`, which
            // revolves about a consumed sketch's `Sk:G20` axis). Removing a consumed
            // sketch from the SCENE DISPLAY is handled render-side (the committed-
            // sketch list honors `removed`); the kernel keeps its geometry resolvable.
            // A removed name not in the map is a silent no-op (established semantics).
        }
        // Ingest any sketch profiles this feature produced (SKETCH features only).
        for (name, profile) in &result.profiles {
            self.profiles.insert(name.clone(), profile.clone());
        }
        // Ingest any named plane frames (DATUM/PLANE features).
        for (name, frame) in &result.frames {
            self.frames.insert(name.clone(), *frame);
        }
        // Ingest any named axis lines (SKETCH line geometries).
        for (name, axis) in &result.axes {
            self.axes.insert(name.clone(), *axis);
        }
        // Ingest any named path chains (SKETCH geometry chains).
        for (name, names) in &result.path_segment_names {
            self.path_segment_names.insert(name.clone(), names.clone());
        }
        for (name, label) in &result.path_labels {
            self.path_labels.insert(name.clone(), label.clone());
        }
        for (name, axes) in &result.path_segment_axes {
            self.path_segment_axes.insert(name.clone(), axes.clone());
        }
        for (name, path) in &result.paths {
            self.paths.insert(name.clone(), path.clone());
        }
        // Ingest any named world points (SKETCH points).
        for (name, point) in &result.points {
            self.points.insert(name.clone(), *point);
        }
        // Ingest any harness ports (PORT features).
        for (name, port) in &result.ports {
            self.ports.insert(name.clone(), port.clone());
        }
        for (legacy, canonical) in &result.solid_aliases {
            self.solid_aliases.insert(legacy.clone(), canonical.clone());
        }
        // Ingest any component records (ACOMP features).
        for record in &result.components {
            // A re-placed flexible instance re-expands from its fresh pose.
            let prefix = format!("{}:", record.id);
            self.occurrences.retain(|id, _| !id.starts_with(&prefix));
            self.components.insert(record.id.clone(), record.clone());
        }
        // Insert the added solids' names FIRST so the resident-handle set is
        // complete (a name colliding with another solid ADDED in the same result
        // is still a collision).
        for added in &result.added {
            self.solids.insert(added.name.clone(), added.handle);
        }
        if !result.id.is_empty() {
            let mut outputs = result.output_sources.clone();
            outputs.extend(result.added.iter().map(|added| added.name.clone()));
            self.feature_outputs.insert(result.id.clone(), outputs);
        }
        let resident: std::collections::HashSet<u32> = self.solids.values().copied().collect();
        for added in &result.added {
            for (face_id, name) in &added.face_names {
                self.check_name_collision(name, added.handle, &added.name, &resident, true);
                self.faces.insert(
                    name.clone(),
                    FaceRef {
                        handle: added.handle,
                        face_id: *face_id,
                    },
                );
            }
            for (edge_id, name) in &added.edge_names {
                self.check_name_collision(name, added.handle, &added.name, &resident, false);
                self.edges.insert(
                    name.clone(),
                    EdgeRef {
                        handle: added.handle,
                        edge_id: *edge_id,
                    },
                );
            }
            // Container groups. NOT collision-checked: a container is a name for
            // faces this same solid owns, never a claim on another solid's name,
            // and a real face by that name always wins (both resolvers try the
            // exact maps first). Stored as member NAMES and resolved on lookup,
            // so a group survives the solid being consumed and re-registered by a
            // later feature (name fidelity carries the members across).
            for (container, members) in &added.face_groups {
                self.face_groups.insert(container.clone(), members.clone());
            }
            for (container, members) in &added.edge_groups {
                self.edge_groups.insert(container.clone(), members.clone());
            }
        }
    }

    /// The name the body `handle` stands under in the scene; of several the smallest, as the features themselves choose.
    pub(crate) fn name_of_solid(&self, handle: u32) -> Option<&str> {
        self.solids.iter().filter(|(_, other)| **other == handle).map(|(name, _)| name.as_str()).min()
    }

    /// Record a naming-contract collision if `name` (a face when `is_face`, else
    /// an edge) already maps to a DIFFERENT still-RESIDENT solid — an added
    /// solid's name stealing another live solid's. A `prev` handle no longer in
    /// `resident` is a stale leftover (rollback / cache eviction), not a
    /// violation, so it is ignored. The message names the offender + the resident
    /// owner and points at the fix.
    fn check_name_collision(
        &mut self,
        name: &str,
        handle: u32,
        solid_name: &str,
        resident: &std::collections::HashSet<u32>,
        is_face: bool,
    ) {
        let prev = if is_face {
            self.faces.get(name).map(|face| face.handle)
        } else {
            self.edges.get(name).map(|edge| edge.handle)
        };
        let Some(prev_handle) = prev else { return };
        if prev_handle == handle || !resident.contains(&prev_handle) {
            return;
        }
        let owner = self.name_of_solid(prev_handle).unwrap_or("another resident solid");
        let kind = if is_face { "face" } else { "edge" };
        // One line PER colliding name; the `namespace_copy_names` hint is appended
        // ONCE per feature error where these lines are joined (execute_history).
        self.name_collisions.push(format!(
            "naming-contract violation: solid `{solid_name}` {kind} name `{name}` \
             collides with resident solid `{owner}` (two live solids must not share a \
             face/edge name)."
        ));
    }
}

/// Join a feature's per-name collision lines into ONE error string, appending the
/// `namespace_copy_names` fix hint exactly ONCE (a copy-feature can collide on
/// dozens of names — repeating the hint per name buried the signal). Shared so the
/// surfacing in `execute_history` and its test agree on the wording.
pub(crate) fn name_collision_error(lines: &[String]) -> String {
    let mut message = lines.join("; ");
    message.push_str(
        " — an operation that COPIES geometry (mirror / pattern / transform-copy / \
         any new one) must call `common::namespace_copy_names(&mut solid, suffix)` \
         so the copy's faces and edges get UNIQUE names.",
    );
    message
}

// ===========================================================================
// FeatureContext — everything a feature's `execute(ctx)` needs
// ===========================================================================

/// The read-only context handed to each feature's `execute`. Features resolve
/// their `reference_selection` params against `scene` and read numeric params via
/// [`FeatureContext::number`] (which evaluates expression strings against `env`).
pub struct FeatureContext<'a> {
    pub id: String,
    pub feature_type: String,
    pub params: &'a serde_json::Value,
    /// The feature's `persistentData` (round-tripped from the saved part file).
    /// The SKETCH feature reads its `sketch` + `basis` here (the scene-computed
    /// plane frame stays caller-side per directive §1 and is marshaled in via this).
    pub persistent: &'a serde_json::Value,
    pub env: &'a Env,
    pub scene: &'a SceneMap,
    /// `Some` when the history walk knows nothing that follows this feature
    /// references the solids it consumes, by face name or by persistent data
    ///: the boolean feature may then re-seat an operand's
    /// cylinder seam before imprint. `None` (the walk cannot tell, or a later
    /// feature might reference them, or a direct `execute_feature` call)
    /// never re-seats.
    pub later_inputs: Option<&'a [String]>,
    /// The references that hold a seam rejoin back. `Some` lets a feature's
    /// boolean join a cylinder wall split only along its seam, unless one of
    /// them would read the joined body differently: none for a new feature,
    /// and for one saved before the rule those its followers held then
    /// ([`later_features`]). `None` (a direct `execute_feature` call, an
    /// internal sub-feature, a feature saved with persistent data after it)
    /// never joins.
    pub rejoin_references: Option<&'a [String]>,
    /// Sweep a face boundary of one closed edge as two half walls, as when the
    /// feature was made ([`rim_halves`]).
    pub rim_halves: bool,
}

impl<'a> FeatureContext<'a> {
    /// The raw param value (an object field of `inputParams`), if present.
    pub fn param(&self, key: &str) -> Option<&serde_json::Value> {
        self.params.get(key)
    }

    /// A numeric param: a JSON number passes through; a JSON string is evaluated
    /// as an expression against the shared env; anything else is an error. This is
    /// how a feature declares which of its params are numeric (the engine has no
    /// per-feature schema).
    pub fn number(&self, key: &str) -> Result<f64, String> {
        match self.param(key) {
            Some(serde_json::Value::Number(number)) => number
                .as_f64()
                .ok_or_else(|| format!("param `{key}` is not a finite number")),
            Some(serde_json::Value::String(source)) => self
                .env
                .eval(source)
                .map_err(|error| format!("param `{key}`: {error}")),
            Some(other) => Err(format!(
                "param `{key}` must be a number or expression string, found {other}"
            )),
            None => Err(format!("missing required param `{key}`")),
        }
    }

    /// A string param (read verbatim — never expression-evaluated; used for ids
    /// and `reference_selection` names). Contract surface for fan-out features;
    /// the two implemented features read the id via `ctx.id` directly.
    #[allow(dead_code)]
    pub fn string(&self, key: &str) -> Option<String> {
        match self.param(key) {
            Some(serde_json::Value::String(text)) => Some(text.clone()),
            _ => None,
        }
    }

    /// A convenience [`FeatureResult::refuse`] carrying this feature's id +
    /// type: text from a stringly producer, or a typed [`KernelRefusal`].
    pub fn fail(&self, refusal: impl Into<FeatureRefusal>) -> FeatureResult {
        FeatureResult::refuse(self.id.clone(), self.feature_type.clone(), refusal)
    }
}

/// What a SUCCESSFUL feature did with what it was asked, when that is not
/// "everything, exactly" (plan: typed-refusal-reporting, item 3). Requested and
/// applied are reference names as the document wrote them; every rejected one
/// says which kind of rejection and why. A partial fulfilment is a different
/// answer from the one asked for, so it is reported on the feature that made it
/// and displayed by the app beside the feature; it is never a refusal class
/// (a partial selection is a separate outcome) and never carries geometry.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Fulfilment {
    pub requested: Vec<String>,
    pub applied: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rejected: Vec<Rejected>,
    /// Edges the feature acted on that were NOT selected: today a fillet
    /// whose selection ends inside a tangent chain and refused there, rerun
    /// once along the open chain
    /// (`common::open_tangent_chain_extension`). Their names, in walk order.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub extended: Vec<String>,
    /// Edges the fillet's "Follow tangent" option added to the selection:
    /// the unselected edges on the selected edges' G1 tangent chains
    /// (`common::tangent_chain_expansion`), in walk order. Reported so the
    /// user sees what was filleted beyond the picks.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub followed: Vec<String>,
}

impl Fulfilment {
    /// Something asked for was not done.
    pub fn is_partial(&self) -> bool {
        !self.rejected.is_empty()
    }

    /// One line for a report or a tree leaf: "2 of 3 selected references
    /// applied; `ghost` resolves to nothing on this model". Without a list of
    /// the requested ones there is no count, only what was not acted on.
    pub fn summary(&self) -> String {
        let mut notes: Vec<String> = self
            .rejected
            .iter()
            .map(|rejected| format!("`{}` {}", rejected.name, rejected.reason))
            .collect();
        if !self.extended.is_empty() {
            let names: Vec<String> = self.extended.iter().map(|name| format!("`{name}`")).collect();
            notes.push(format!(
                "the selection ends inside a tangent chain, so the fillet continued along it onto {}",
                names.join(", ")
            ));
        }
        if !self.followed.is_empty() {
            let names: Vec<String> = self.followed.iter().map(|name| format!("`{name}`")).collect();
            notes.push(format!(
                "Follow tangent added {} tangent-chain edge{}: {}",
                self.followed.len(),
                if self.followed.len() == 1 { "" } else { "s" },
                names.join(", ")
            ));
        }
        if self.requested.is_empty() {
            return notes.join("; ");
        }
        format!(
            "{} of {} selected reference{} applied; {}",
            self.applied.len(),
            self.requested.len(),
            if self.requested.len() == 1 { "" } else { "s" },
            notes.join("; ")
        )
    }
}

/// One reference a successful feature did not act on.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct Rejected {
    pub name: String,
    pub kind: RejectedKind,
    pub reason: String,
}

impl Rejected {
    /// A name that resolves to no entity of the scene.
    fn lost(name: &str) -> Self {
        Self { name: name.to_string(), kind: RejectedKind::Unresolved, reason: "resolves to nothing on this model".into() }
    }
}

/// Why a reference was rejected. Closed; a new kind is a producer that exists.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RejectedKind {
    /// The name resolves to no entity of the scene.
    Unresolved,
    /// The feature was given nothing to act on (an Offset Shell with no
    /// opening face and no solid): it did nothing, and says so.
    NothingSelected,
    /// The reference resolved but the feature could not build the geometry
    /// asked for on it (a weld bead on a seam the bead builder cannot follow):
    /// the rest of the feature stands, and it says what is missing.
    NotBuilt,
}

/// What a feature's `build` hands back when it refuses. A feature that drives
/// a typed producer propagates the [`KernelRefusal`] whole (`?` converts it),
/// so its class reaches [`FeatureResult::refusal`]; one that drives a stringly
/// producer propagates the text. There is no `From<FeatureRefusal> for
/// String`: the text of a typed refusal is read through
/// [`FeatureRefusal::message`], never by dropping the class.
#[derive(Clone, Debug, PartialEq)]
pub enum FeatureRefusal {
    Text(String),
    Typed(KernelRefusal),
}

impl FeatureRefusal {
    /// The human text either way, verbatim.
    pub fn message(&self) -> &str {
        match self {
            Self::Text(message) => message,
            Self::Typed(refusal) => &refusal.message,
        }
    }
}

impl From<String> for FeatureRefusal {
    fn from(message: String) -> Self {
        Self::Text(message)
    }
}

impl From<&str> for FeatureRefusal {
    fn from(message: &str) -> Self {
        Self::Text(message.to_string())
    }
}

impl From<KernelRefusal> for FeatureRefusal {
    fn from(refusal: KernelRefusal) -> Self {
        Self::Typed(refusal)
    }
}

impl std::fmt::Display for FeatureRefusal {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.message())
    }
}

// ===========================================================================
// Dispatch — a match on `feature_type` to the owning `features/<feat>.rs`
// ===========================================================================

/// Extract the feature id from `inputParams` (`id`, falling back to the
/// non-enumerable `featureID`). The solid + all face/edge names are prefixed
/// with this id, so name fidelity depends on it.
pub(crate) fn extract_id(params: &serde_json::Value) -> String {
    for key in ["id", "featureID"] {
        if let Some(serde_json::Value::String(text)) = params.get(key) {
            if !text.is_empty() {
                return text.clone();
            }
        }
    }
    String::new()
}

/// Resolve one feature descriptor to a [`FeatureResult`] against the current
/// scene. Each stub's arm calls its own `features::<feat>::execute` so a fan-out
/// agent implementing a feature touches ONLY that file — never this dispatch.
pub fn execute_feature(
    descriptor: &FeatureDescriptor,
    env: &Env,
    scene: &SceneMap,
) -> FeatureResult {
    execute_feature_with_later(descriptor, env, scene, None, None, rim_halves::marked(descriptor))
}

/// [`execute_feature`] with what the history walk knows about the features
/// after this one ([`FeatureContext::later_inputs`]).
pub(crate) fn execute_feature_with_later(
    descriptor: &FeatureDescriptor,
    env: &Env,
    scene: &SceneMap,
    later_inputs: Option<&[String]>,
    rejoin_references: Option<&[String]>,
    rim_halves: bool,
) -> FeatureResult {
    let id = extract_id(&descriptor.input_params);
    let feature_type = descriptor.feature_type.clone();
    // The feature fence: component geometry is valid input for sketch
    // attach/project and assembly constraints ONLY. A modeling feature naming
    // it as an operand fails cleanly HERE — the one altitude every feature
    // passes through — instead of per-feature checks. Free for componentless
    // scenes (the walk is skipped entirely).
    if let Err(message) = component::enforce_reference_fence(&feature_type, descriptor, scene) {
        return FeatureResult::error(id, feature_type, message);
    }
    let ctx = FeatureContext {
        id: id.clone(),
        feature_type: feature_type.clone(),
        params: &descriptor.input_params,
        persistent: &descriptor.persistent_data,
        env,
        scene,
        later_inputs,
        rejoin_references,
        rim_halves,
    };
    // A long or class name ("CHAMFER", "PLANE") reads as its short one:
    // `feature_types` holds the list.
    let mut result = match canonical_type(&feature_type) {
        // --- Fully implemented (the exemplary pattern) ---
        "P.CU" => features::cube::execute(&ctx),
        "P.S" => features::sphere::execute(&ctx),
        // --- Solid-producing primitives ---
        "P.CY" => features::cylinder::execute(&ctx),
        "P.CO" => features::cone::execute(&ctx),
        "P.T" => features::torus::execute(&ctx),
        "P.PY" => features::pyramid::execute(&ctx),
        "P.PH" => features::polyhedron::execute(&ctx),
        "HULL" => features::hull::execute(&ctx),
        "MINKOWSKI" => features::minkowski::execute(&ctx),
        "NS" => features::nurbs_solid::execute(&ctx),
        // --- Add-material ---
        "E" => features::extrude::execute(&ctx),
        "R" => features::revolve::execute(&ctx),
        "LOFT" => features::loft::execute(&ctx),
        "FILL" => features::fill::execute(&ctx),
        "SW" => features::sweep::execute(&ctx),
        "SWP" => features::path_sweep::execute(&ctx),
        "RIB" => features::rib::execute(&ctx),
        "TU" => features::tube::execute(&ctx),
        // --- Edit / boolean / transform ---
        "B" => features::boolean::execute(&ctx),
        "M" => features::mirror::execute(&ctx),
        "SPL" => features::split::execute(&ctx),
        "SPF" => features::split_face::execute(&ctx),
        "EMB" => features::emboss::execute(&ctx),
        "XFORM" => features::transform::execute(&ctx),
        "PATTERN" => features::pattern::execute(&ctx),
        // --- Dressups ---
        "F" => features::fillet::execute(&ctx),
        "CH" => features::chamfer::execute(&ctx),
        "O.S" => features::offset_shell::execute(&ctx),
        "O.F" => features::offset_face::execute(&ctx),
        "PF" => features::push_face::execute(&ctx),
        "TF" => features::transform_face::execute(&ctx),
        "DF" => features::delete_face::execute(&ctx),
        "RFS" => features::refit_faces::execute(&ctx),
        "DFF" => features::deform_face::execute(&ctx),
        "DRAFT" => features::draft::execute(&ctx),
        "SEW" => features::sew_to_solid::execute(&ctx),
        "THK" => features::thicken::execute(&ctx),
        "H" => features::hole::execute(&ctx),
        // --- No-kernel-op / long tail ---
        "IMPORT3D" => features::import3d::execute(&ctx),
        "SM.TAB" => features::sheet_metal_tab::execute(&ctx),
        "SM.CF" => features::sheet_metal_contour_flange::execute(&ctx),
        "SM.F" => features::sheet_metal_flange::execute(&ctx),
        "SM.HEM" => features::sheet_metal_hem::execute(&ctx),
        "SM.CLOSED_CORNER" => features::sheet_metal_closed_corner::execute(&ctx),
        "SM.MIRROR" => features::sheet_metal_mirror::execute(&ctx),
        "SM.FILLET" => features::sheet_metal_corner::execute_fillet(&ctx),
        "SM.CHAMFER" => features::sheet_metal_corner::execute_chamfer(&ctx),
        "SM.CUTOUT" => features::sheet_metal_cutout::execute(&ctx),
        "SM.UNFOLD" => features::sheet_metal_unfold::execute(&ctx),
        // --- Assemblies: one placed parts-library instance. Keep these
        //     literals in sync with `parts_library::is_acomp_type` (the
        //     fingerprint-mix + GC hooks key on the same strings). ---
        "LINK" => links::execute(&ctx),
        "FRAME_LAYOUT" => links::members::execute(&ctx),
        "ACOMP" => features::assembly_component::execute(&ctx),
        // Pattern Component: instances of placed components that follow a seed.
        "APAT" => features::assembly_pattern::execute(&ctx),
        // --- Construction geometry that registers named plane frames (headless
        //     sketch-plane resolution) ---
        "D" => features::datum::execute(&ctx),
        "P" => features::plane::execute(&ctx),
        // --- Sketch: solves + extracts a profile the add-material features consume ---
        "S" => features::sketch::execute(&ctx),
        // --- 3D sketch: free-space points/lines/arcs/beziers solved in 3D, published as paths ---
        "S3D" => features::sketch3d::execute(&ctx),
        // --- Non-solid construction geometry: editor-drawn pass-throughs ---
        "SP" => features::spline::execute(&ctx),
        "FRAME" => features::member::execute(&ctx),
        "FRAME.BEND" => features::member_bend::execute(&ctx),
        "FRAME.PLATE" => features::frame_plate::execute(&ctx),
        "WELDMENT.CUT" => features::weldment_cut::execute(&ctx),
        "WELD" => features::weld::execute(&ctx),
        "WELD.GROOVE" => features::weld::groove::execute(&ctx),
        "WELD.CUSTOM" => features::weld::custom::execute(&ctx),
        "GEAR.SPUR" => features::gear::spur::execute(&ctx),
        "GEAR.HELICAL" => features::gear::helical::execute(&ctx),
        "GEAR.HERRINGBONE" => features::gear::helical::execute_herringbone(&ctx),
        "GEAR.RACK" => features::gear::rack::execute(&ctx),
        "GEAR.RING" => features::gear::ring::execute(&ctx),
        "GEAR.SPROCKET" => features::gear::sprocket::execute(&ctx),
        "GEAR.TIMING_PULLEY" => features::gear::timing_pulley::execute(&ctx),
        "GEAR.SPLINE_STRAIGHT" => features::gear::straight_spline::execute(&ctx),
        "GEAR.SPLINE_INV" => features::gear::involute_spline::execute(&ctx),
        "GEAR.RATCHET" => features::gear::ratchet::execute(&ctx),
        "GEAR.GENEVA" => features::gear::geneva::execute(&ctx),
        "GEAR.WORM" => features::gear::worm::execute(&ctx),
        "GEAR.CYCLO_DISC" => features::gear::cycloidal::execute_disc(&ctx),
        "GEAR.CYCLO_RING" => features::gear::cycloidal::execute_ring(&ctx),
        "GEAR.CYCLOIDAL" => features::gear::cycloidal_gear::execute(&ctx),
        "GEAR.BEVEL" => features::gear::bevel::execute(&ctx),
        "GEAR.ELLIPTICAL" => features::gear::elliptical::execute(&ctx),
        "GEAR.WORM_WHEEL" => features::gear::worm_wheel::execute(&ctx),
        "GEAR.CROWN" => features::gear::crown::execute(&ctx),
        "GEAR.LANTERN" => features::gear::lantern::execute(&ctx),
        "GEAR.STAR" => features::gear::star::execute(&ctx),
        "GEAR.BEVELOID" => features::gear::beveloid::execute(&ctx),
        "GEAR.LOBED" => features::gear::lobed::execute(&ctx),
        "WELD.TACK" => features::weld::execute_tack(&ctx),
        "WELD.SPOT" => features::weld::lap::execute_spot(&ctx),
        "WELD.RSEAM" => features::weld::lap::execute_seam(&ctx),
        "WELD.PLUG" => features::weld::lap::execute_plug(&ctx),
        "WELD.EDGE" => features::weld::groove::edge::execute_edge(&ctx),
        "WELD.CORNER" => features::weld::groove::edge::execute_corner(&ctx),
        "WELD.SURF" => features::weld::groove::edge::execute_surfacing(&ctx),
        "WP" => features::waypoint::execute(&ctx),
        "HX" => features::helix::execute(&ctx),
        // --- Scoped extensions cannot replace built-ins. ---
        _ if feature_type.contains('/') => extension::execute(&ctx),
        // --- Genuinely unknown type string ---
        _ => FeatureResult::error(id, feature_type.clone(), format!("unknown feature type '{feature_type}'")),
    };
    // Every entry point (the history walk and a direct `execute_feature`)
    // reports a removal spelled as a legacy solid alias by its resident name.
    scene.canonical_removed(&mut result);
    result
}

// ===========================================================================
// The incremental history cache — dependency-driven dirty tracking
// ===========================================================================
//
// A feature is DIRTY when it itself changed (its serialized descriptor hash — or
// the expression env — differs) or when a NAME it references was (re)produced,
// removed, or re-resolved differently since its cached run. Everything else is
// CLEAN: its cached result (resident handles, profiles, frames, axes, paths)
// replays into the scene untouched and is flagged `reused` so the caller skips display
// rebuild. Dependency edges come from the exact-match name contract itself
// (contract rule 1): any string in a feature's params matching a name produced
// earlier in the history IS a reference.
//
// OWNERSHIP: cache entries own the handles their feature produced. A handle (and
// its sheet-metal tree) is freed exactly when its producing entry is invalidated
// (feature dirty/deleted, or `clear_history_cache`). Nothing else frees scene
// handles — not `SceneMap::apply`, and not the caller (display Solids are non-owning
// views post-flip). Consumed intermediates therefore stay resident until an edit
// invalidates their producer: the accepted memory cost of incremental replay.

/// One cached feature execution.
struct CachedFeature {
    /// A component's resident members were re-posed after feature execution.
    /// Its cached pre-solve component record must not replay against those
    /// mutated handles, even when authored expressions evaluate identically.
    posed_externally: bool,
    /// Hash of `type` + `inputParams` + `persistentData` + the env fingerprint.
    fingerprint: u64,
    /// The successful result (errored results are NEVER cached — an errored
    /// feature is unconditionally dirty next run).
    result: FeatureResult,
    /// The referenced names that RESOLVED against the names available at its
    /// position in the history. Compared for equality each run: a reference that
    /// starts/stops resolving (producer added/deleted/reordered) flips dirty.
    consumed: std::collections::BTreeSet<String>,
    /// Every name this feature produced or removed — the invalidation blast
    /// radius handed to `changed` when the entry dies.
    touched: HashMap<String, ()>,
    /// Content hash of this feature's EFFECTIVE inputs: its own `fingerprint`
    /// PLUS, for every consumed name, the producing feature's `output_version`
    /// (a Merkle hash over the feature DAG). This is what makes reuse correct
    /// ACROSS runs — including after a stop-point edit re-caches an upstream
    /// feature so it looks "clean" on the next full run. The per-run `changed`
    /// wavefront (below) only sees dirtiness WITHIN one run; this sees it across
    /// runs by comparing the input content directly. See `feature_output_version`.
    output_version: u64,
}

thread_local! {
    /// Feature id -> its cached execution, persisted across `execute_history`
    /// calls (same thread = same wasm instance).
    static HISTORY_CACHE: std::cell::RefCell<HashMap<String, CachedFeature>> =
        std::cell::RefCell::new(HashMap::new());
}

/// In-place component motion invalidates the cached producer, but must not
/// free its handles until the next rebuild (the current scene still uses them).
fn mark_component_cache_posed(id: &str) {
    // A sub-assembly's own solve runs inside an isolated part run, whose
    // component ids (`ACOMP1`, …) are the SUB-document's and name different
    // features of the parent's cache: marking them would force the parent's
    // unrelated ACOMPs to re-run. The isolated run never caches, so there is
    // nothing of its own to mark.
    if parts_library::in_isolated_run() {
        return;
    }
    // A pattern instance (`APAT1.ACOMP3.i2`) is cached under its pattern.
    let id = id.split('.').next().unwrap_or(id);
    HISTORY_CACHE.with(|cache| {
        if let Some(entry) = cache.borrow_mut().get_mut(id) {
            entry.posed_externally = true;
        }
    });
}

/// Free a dead entry's owned resources: each produced handle and its
/// sheet-metal tree. The SINGLE place cached handles die.
fn free_entry(entry: &CachedFeature) {
    for added in &entry.result.added {
        sheet_metal::remove_tree(added.handle);
        crate::free_registered_solid(added.handle);
    }
}

/// Drop the whole cache, freeing every owned handle + tree. Called by the caller on a
/// part/document switch (and by every Rust test for hermeticity).
pub fn clear_history_cache() {
    HISTORY_CACHE.with(|cache| {
        let mut cache = cache.borrow_mut();
        for entry in cache.values() {
            free_entry(entry);
        }
        cache.clear();
    });
    sheet_metal::clear_trees();
    // Memoized part rebuilds (the self-heal / insert lane).
    parts_library::clear_rebuilt_memo();
    // The per-coedge reading memo the boolean's operand preparation keeps.
    crate::clear_reading_memos();
    // The per-face mesh fragments the soundness scan and the display share.
    crate::watertight_tessellation::clear_face_memo();
    crate::soundness::pair_memo::clear();
    crate::soundness::fold_memo::clear();
    crate::pair_classification::clear_classify_memo();
    // The wire-harness tail's bundle solids are owned outside the per-feature
    // entries; they die with the cache too.
    wire_harness::clear_cache();
    // Document-switch semantics: the parts library is per-document state and
    // resets with the cache (the next run's request block re-seeds it).
    parts_library::clear_all();
}

/// wasm boundary for [`clear_history_cache`].
#[wasm_bindgen]
pub fn clear_history_cache_json() {
    clear_history_cache();
}

/// Stable-enough fingerprint of one descriptor, with its expression-bearing
/// string leaves EVALUATED against `env`. `DefaultHasher` is stable within a
/// process, which is exactly the cache's lifetime.
///
/// This is what makes expression-edit invalidation FINE-GRAINED: an edit to the
/// expression sheet (or the configurator) only moves the fingerprint of a feature
/// whose parameter VALUES actually change, instead of the old coarse
/// `env_fingerprint` that hashed the whole sheet into every feature and thus
/// dirtied everything. The env's variable + configurator values reach a feature
/// only through the string params it evaluates, so hashing those evaluated values
/// captures exactly the feature's dependency on the sheet.
fn descriptor_fingerprint(descriptor: &FeatureDescriptor, env: &Env) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    descriptor.feature_type.hash(&mut hasher);
    extension::identity(&descriptor.feature_type).hash(&mut hasher);
    // Both param sources: `persistent_data` (e.g. sketch coordinates) can hold
    // expression strings too, so it must be evaluated or an expression-driven
    // sketch coord would go stale on a sheet edit.
    // The Colour field is left out: a recolour must not rerun the feature or
    // anything below it (`colour` resolves at the run's tail).
    match descriptor.input_params.as_object() {
        Some(params) if params.contains_key(colour::PARAM) => {
            let mut params = params.clone();
            params.remove(colour::PARAM);
            hash_evaluated(&serde_json::Value::Object(params), env, &mut hasher);
        }
        _ => hash_evaluated(&descriptor.input_params, env, &mut hasher),
    }
    // A window's endpoints are expressions inside a single form field.
    // They must refit when a driving expression changes, even though the
    // whole field is not itself an expression.
    if descriptor.feature_type == "WELD" && has_controlled_fillet_stations(&descriptor.input_params) {
        if let Some(source) = descriptor.input_params.get("noWeldWindows") {
            match features::weld::stations::parse_windows(Some(source), env) {
                Ok(windows) => {
                    for (start, stop) in windows {
                        start.to_bits().hash(&mut hasher);
                        stop.to_bits().hash(&mut hasher);
                    }
                }
                Err(reason) => reason.hash(&mut hasher),
            }
        }
    }
    hash_evaluated(&descriptor.persistent_data, env, &mut hasher);
    hasher.finish()
}

/// Feed a descriptor value into the hasher with every string leaf contributing
/// BOTH its raw text AND, if it parses as an expression, its evaluated value.
///
/// - Raw-ALWAYS keeps verbatim-read strings (ids, `reference_selection` names,
///   enum codes) honest: swapping one for a *different* string that happens to
///   evaluate to the same number still moves the hash.
/// - The evaluated value is what lets an UNRELATED sheet edit leave a
///   numeric-expression field untouched (its raw text `"w"` is unchanged and its
///   value only moves when `w` moves).
/// - A non-expression string simply fails to `eval` and contributes only its raw
///   text. A reference name that collides with a variable evaluates too → at
///   worst a harmless FALSE-dirty when that variable is edited (never a stale
///   reuse; the reference's real dependency rides the consumed-set /
///   `output_version`).
///
/// Object keys are visited in sorted order so the hash is representation-stable.
fn hash_evaluated(value: &serde_json::Value, env: &Env, hasher: &mut impl std::hash::Hasher) {
    use std::hash::Hash;
    match value {
        serde_json::Value::String(text) => {
            0u8.hash(hasher);
            text.hash(hasher);
            // Only attempt the (parsing) eval on strings short enough to be a real
            // expression — `persistent_data` can be large, and the raw text above
            // already covers everything for correctness.
            if text.len() <= 64 {
                if let Ok(number) = env.eval(text) {
                    1u8.hash(hasher);
                    number.to_bits().hash(hasher);
                }
            }
        }
        serde_json::Value::Array(items) => {
            2u8.hash(hasher);
            for item in items {
                hash_evaluated(item, env, hasher);
            }
        }
        serde_json::Value::Object(map) => {
            3u8.hash(hasher);
            let mut keys: Vec<&String> = map.keys().collect();
            keys.sort();
            for key in keys {
                key.hash(hasher);
                hash_evaluated(&map[key], env, hasher);
            }
        }
        other => {
            // Number / bool / null — canonical serialized form.
            4u8.hash(hasher);
            other.to_string().hash(hasher);
        }
    }
}

/// Every suffix a stored reference can carry that is an ALIAS for the SKETCH it
/// names rather than a produced name of its own. The kernel run publishes a
/// sketch's profile under the bare sketch id, and each of these spellings
/// resolves back to it:
///
/// - `:PROFILE` — the profile's face-name spelling ([`SceneMap::resolve_profile`]
///   and [`SceneMap::resolve_path`] both strip it).
/// - `:FACE` — the RENDER-side display sheet a committed sketch is drawn as; its
///   one planar face is PICKED as `{sketch}:FACE` (`abi::display`), a name the
///   kernel run NEVER materializes, so `available` can only ever hold the base.
///   `features::common::normalize_profile_alias` strips it at execute time, and
///   real saved models store exactly this spelling for a sketch pick — leaving it
///   un-canonicalised here is what kept a sketch edit from re-running its extrude.
///
/// Field-blind on purpose: a false-dirty from an unrelated string that happens to
/// end this way is harmless, a missed edge is stale geometry.
pub const SKETCH_REFERENCE_ALIASES: [&str; 2] = [":PROFILE", ":FACE"];

/// THE sketch-name rule, the one every profile/path consumer, the dirty
/// tracker (`scan_consumed`), the render gizmo and the CAM chain use: `name`
/// with ONE trailing [`SKETCH_REFERENCE_ALIASES`] suffix stripped, or `None`
/// when it carries none (or nothing would remain). Resident solid faces are
/// `{solid}|{face}[n]` and end in neither suffix.
pub fn sketch_alias_base(name: &str) -> Option<&str> {
    SKETCH_REFERENCE_ALIASES
        .iter()
        .find_map(|alias| name.strip_suffix(alias))
        .filter(|base| !base.is_empty())
}

/// The canonical sketch id `name` spells: [`sketch_alias_base`], or `name`
/// itself when it carries no alias.
pub fn canonical_sketch_name(name: &str) -> &str {
    sketch_alias_base(name).unwrap_or(name)
}

/// Look `name` up by the sketch-name rule: the EXACT key first (a real name
/// that happens to end in an alias suffix is never rewritten), then its
/// [`sketch_alias_base`]. Returns the stored key with the value.
pub fn sketch_alias_lookup<'a, V>(map: &'a HashMap<String, V>, name: &str) -> Option<(&'a str, &'a V)> {
    map.get_key_value(name)
        .or_else(|| sketch_alias_base(name).and_then(|base| map.get_key_value(base)))
        .map(|(key, value)| (key.as_str(), value))
}

/// Collect every string in the descriptor (inputParams + persistentData,
/// recursively) that EXACT-matches a name available earlier in the history
/// (directly, or with a selection ALIAS suffix — [`SKETCH_REFERENCE_ALIASES`] —
/// stripped) — the feature's resolvable reference set.
/// Whether a feature's persistent data holds anything (a later feature's
/// id-based references live there).
fn has_persistent_data(value: &serde_json::Value) -> bool {
    match value {
        serde_json::Value::Null => false,
        // A gear's `gearData` is derived output (diameters, thicknesses) and
        // holds no reference, so it alone does not count; nor does a draft's
        // `draft` (its resolved pull and neutral point, numbers only), nor a
        // rectangular tube's `tubeSection` (its preview frame, numbers only).
        serde_json::Value::Object(map) => map.keys().any(|key| key != "gearData" && key != "draft" && key != "tubeSection"),
        serde_json::Value::Array(items) => !items.is_empty(),
        serde_json::Value::String(text) => !text.is_empty(),
        _ => true,
    }
}

/// The boolean's seam re-seat gate: `None` when a feature
/// after it carries persistent data (an id-based reference this walk cannot
/// read) or it consumes no resident solid; otherwise every face and edge name
/// of the solids it consumes that a later feature's inputParams text spells
/// (every derived edge name embeds its faces' names), sorted. The kernel
/// re-seats only a wall none of these names touches.
fn seam_reseat_references(
    consumed: &std::collections::BTreeSet<String>,
    scene: &SceneMap,
    later_texts: &[String],
    later_persistent: bool,
) -> Option<Vec<String>> {
    if later_persistent {
        return None;
    }
    let handles: Vec<u32> = consumed.iter().filter_map(|name| scene.solids.get(name).copied()).collect();
    if handles.is_empty() {
        return None;
    }
    let spelled = |name: &String| later_texts.iter().any(|text| text.contains(name.as_str()));
    let mut names: Vec<String> = scene
        .faces
        .iter()
        .filter(|(name, face)| handles.contains(&face.handle) && spelled(name))
        .map(|(name, _)| name.clone())
        .chain(scene.edges.iter().filter(|(name, edge)| handles.contains(&edge.handle) && spelled(name)).map(|(name, _)| name.clone()))
        .collect();
    names.sort();
    names.dedup();
    Some(names)
}

/// The texts of the features after `id` that spell it, or a face or edge name
/// of a solid it consumes (a body edge's name embeds its faces' names; a
/// sketch's edge has a name of its own), sorted and deduplicated: the references
/// a seam rejoin (`FeatureContext::rejoin_references`) reads.
fn rejoin_references(
    id: &str,
    consumed: &std::collections::BTreeSet<String>,
    scene: &SceneMap,
    later: &[&str],
) -> Vec<String> {
    let handles: Vec<u32> = consumed.iter().filter_map(|name| scene.solids.get(name).copied()).collect();
    let mut faces: Vec<&str> = scene
        .faces
        .iter()
        .filter(|(_, face)| handles.contains(&face.handle))
        .map(|(name, _)| name.as_str())
        // A derived edge name (`{faceA}|{faceB}[n]`) spells its faces already.
        .chain(
            scene
                .edges
                .iter()
                .filter(|(name, edge)| !name.contains('|') && handles.contains(&edge.handle))
                .map(|(name, _)| name.as_str()),
        )
        .collect();
    if !id.is_empty() {
        faces.push(id);
    }
    sorted_once(later.iter().filter(|text| faces.iter().any(|face| text.contains(face))))
}

/// The later texts that name a face or edge of feature `id`'s blend
/// (`{id}:BLEND:…`), sorted and deduplicated.
fn later_blend_references(id: &str, later: &[&str]) -> Vec<String> {
    let prefix = format!("{}:", features::common::blend_face_base(id));
    sorted_once(later.iter().filter(|text| text.starts_with(&prefix)))
}

fn sorted_once<'t>(texts: impl Iterator<Item = &'t &'t str>) -> Vec<String> {
    let mut texts: Vec<String> = texts.map(|text| text.to_string()).collect();
    texts.sort();
    texts.dedup();
    texts
}

fn scan_consumed(
    descriptor: &FeatureDescriptor,
    available: &HashMap<String, ()>,
) -> std::collections::BTreeSet<String> {
    fn walk(
        value: &serde_json::Value,
        available: &HashMap<String, ()>,
        out: &mut std::collections::BTreeSet<String>,
    ) {
        match value {
            serde_json::Value::String(text) => {
                let trimmed = text.trim();
                if trimmed.is_empty() {
                    return;
                }
                // Record the CANONICAL produced name, not the alias spelling:
                // a `{sketch}:PROFILE` / `{sketch}:FACE` reference resolves
                // against the profile published under `{sketch}`, and the dirty
                // check intersects this set with produced/changed names —
                // recording the alias verbatim made a sketch edit invisible to
                // its consumers (changed = {"S1"}, consumed = {"S1:PROFILE"},
                // no overlap). EXACT match wins first, so a real produced name
                // that happens to end in an alias suffix is never rewritten.
                if let Some((name, _)) = sketch_alias_lookup(available, trimmed) {
                    out.insert(name.to_string());
                }
            }
            serde_json::Value::Array(items) => {
                for item in items {
                    walk(item, available, out);
                }
            }
            serde_json::Value::Object(map) => {
                for item in map.values() {
                    walk(item, available, out);
                }
            }
            _ => {}
        }
    }
    let mut out = std::collections::BTreeSet::new();
    walk(&descriptor.input_params, available, &mut out);
    walk(&descriptor.persistent_data, available, &mut out);
    out
}

/// The EFFECTIVE input hash of one feature: its own descriptor `fingerprint`
/// combined with the `output_version` of every name it consumes. Because each
/// producer's `output_version` is itself computed this way, this is a Merkle hash
/// over the whole upstream DAG: it changes iff the feature's own descriptor OR any
/// transitive input changed. A feature is reusable iff its cached `output_version`
/// still equals this — which is exactly "nothing changed for any of its inputs",
/// and is correct across runs (a stop-point edit that re-cached an upstream feature
/// bumps that feature's version, so this consumer's version no longer matches).
///
/// `consumed` is a `BTreeSet`, so the iteration order is deterministic. A consumed
/// name should always have a version (it came from an already-walked producer); a
/// missing one hashes as `0` rather than panicking.
fn feature_output_version(
    fingerprint: u64,
    consumed: &std::collections::BTreeSet<String>,
    name_version: &HashMap<String, u64>,
) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    fingerprint.hash(&mut hasher);
    for name in consumed {
        name.hash(&mut hasher);
        name_version.get(name).copied().unwrap_or(0).hash(&mut hasher);
    }
    hasher.finish()
}

/// Every name a result adds to the scene: solid/face/edge names, the CONTAINER
/// group aliases, plus the profile/frame/axis/path names from the side-channels.
///
/// This must mirror [`SceneMap::apply`] exactly — every map a name can be
/// RESOLVED from has to be versioned here, or a consumer referencing that name
/// records nothing in its consumed set, its `output_version` never moves, and it
/// replays stale geometry across a real upstream edit.
/// Whether a feature's `suppress` field holds: absent, `null`, `false`, `0`
/// or an empty string is off; `true`, a non-zero number, or an expression
/// that evaluates non-zero (`pins_x == 0`) is on. An expression that does not
/// evaluate is an error naming the field.
fn suppress_holds(descriptor: &FeatureDescriptor, env: &Env) -> Result<bool, String> {
    use serde_json::Value;
    let field = |why: String| format!("suppress: {why}; write 0 (off), 1 (on) or an expression such as `pins_x == 0`");
    match descriptor.input_params.get("suppress") {
        None | Some(Value::Null) => Ok(false),
        Some(Value::Bool(on)) => Ok(*on),
        Some(Value::Number(number)) => Ok(number.as_f64().is_some_and(|value| value != 0.0)),
        Some(Value::String(source)) => {
            let source = source.trim();
            if source.is_empty() {
                return Ok(false);
            }
            let value = match source.parse::<f64>() {
                Ok(value) => value,
                Err(_) => env.eval(source).map_err(|error| field(format!("`{source}` does not evaluate ({error})")))?,
            };
            if value.is_nan() {
                return Err(field(format!("`{source}` is not a number")));
            }
            Ok(value != 0.0)
        }
        Some(other) => Err(field(format!("`{other}` is not a number or an expression"))),
    }
}

/// The suppressed feature a scene name belongs to, as its FIRST cause: a name
/// that feature made when it last ran, a live reference to it
/// (`@feature:<id>`), or a name whose head is its id followed by `:` or `_`
/// (`E1`, `E1:SIDE`, `PAT1_2`; never `E10` or `E1b`, whose heads are other
/// ids). The longest matching head wins.
fn suppressed_owner<'a>(
    name: &str,
    suppressed: &'a std::collections::BTreeMap<String, String>,
    suppressed_names: &'a HashMap<String, String>,
) -> Option<&'a str> {
    if let Some(cause) = suppressed_names.get(name) {
        return Some(cause);
    }
    if let Some(id) = feature_ref_id(name) {
        return suppressed.get(id).map(String::as_str);
    }
    let name = name.trim();
    if let Some(cause) = suppressed.get(name) {
        return Some(cause);
    }
    name.char_indices()
        .filter(|(_, c)| matches!(c, ':' | '_'))
        .filter_map(|(at, _)| suppressed.get(&name[..at]))
        .last()
        .map(String::as_str)
}

/// The references a feature's params make to suppressed features' outputs:
/// `(name, first cause)` for every string that names nothing available and
/// belongs to a suppressed feature ([`suppressed_owner`]). The feature's own
/// `id` is not a reference.
fn suppressed_references(
    params: &serde_json::Value,
    available: &HashMap<String, ()>,
    suppressed: &std::collections::BTreeMap<String, String>,
    suppressed_names: &HashMap<String, String>,
) -> Vec<(String, String)> {
    fn walk(
        value: &serde_json::Value,
        top: bool,
        out: &mut Vec<(String, String)>,
        available: &HashMap<String, ()>,
        suppressed: &std::collections::BTreeMap<String, String>,
        suppressed_names: &HashMap<String, String>,
    ) {
        match value {
            serde_json::Value::String(text) => {
                if !available.contains_key(text.as_str()) && !out.iter().any(|(name, _)| name == text) {
                    if let Some(cause) = suppressed_owner(text, suppressed, suppressed_names) {
                        out.push((text.clone(), cause.to_string()));
                    }
                }
            }
            serde_json::Value::Array(items) => {
                items.iter().for_each(|item| walk(item, false, out, available, suppressed, suppressed_names))
            }
            serde_json::Value::Object(map) => {
                for (key, item) in map {
                    if !(top && key == "id") {
                        walk(item, false, out, available, suppressed, suppressed_names);
                    }
                }
            }
            _ => {}
        }
    }
    let mut out = Vec::new();
    walk(params, true, &mut out, available, suppressed, suppressed_names);
    out
}

/// A feature given a suppressed feature's outputs. When it made nothing and
/// everything it missed belongs to a suppressed feature (and its refusal, if
/// it refused, was for an unresolved reference or carried no class), it
/// PASSES THROUGH EMPTY: no error, no halt, `suppressed_by` the first cause.
/// When it made something, those names leave its unresolved list and a note
/// says what was left out. Any other miss or error stands as it was.
fn pass_through_suppressed(
    result: &mut FeatureResult,
    refs: &[(String, String)],
    suppressed: &std::collections::BTreeMap<String, String>,
    suppressed_names: &HashMap<String, String>,
) {
    let owner = |name: &str| -> Option<String> {
        refs.iter()
            .find(|(reference, _)| reference == name)
            .map(|(_, cause)| cause.clone())
            .or_else(|| suppressed_owner(name, suppressed, suppressed_names).map(str::to_string))
    };
    let (attributed, other): (Vec<String>, Vec<String>) =
        result.unresolved.iter().cloned().partition(|name| owner(name).is_some());
    let made_nothing = produced_names(result).is_empty() && result.removed.is_empty();
    let refused_for_a_reference = match &result.refusal {
        None => true,
        Some(refusal) => matches!(&refusal.class, crate::RefusalClass::InvalidInput { what } if what == "unresolved_reference"),
    };
    if other.is_empty() && made_nothing && (result.error.is_none() || refused_for_a_reference) {
        let cause = attributed.first().and_then(|name| owner(name)).unwrap_or_else(|| refs[0].1.clone());
        let mut passed = FeatureResult::empty(result.id.clone(), result.feature_type.clone());
        passed.suppressed_by = Some(cause);
        *result = passed;
        return;
    }
    if result.error.is_some() {
        return;
    }
    // What was suppressed on purpose is no lost pick, also not the plane of a
    // sketch at its stored position, which is in no `unresolved` list.
    if let Some(fulfilment) = &mut result.fulfilment {
        fulfilment.rejected.retain(|rejected| rejected.kind != RejectedKind::Unresolved || owner(&rejected.name).is_none());
        if fulfilment.rejected.is_empty() && fulfilment.extended.is_empty() && fulfilment.followed.is_empty() {
            result.fulfilment = None;
        }
    }
    if !attributed.is_empty() {
        let mut causes: Vec<String> = attributed.iter().filter_map(|name| owner(name)).collect();
        causes.sort();
        causes.dedup();
        result.unresolved = other;
        result.notes.push(format!("left out {}: suppressed", causes.join(", ")));
    }
}

/// The last word on lost picks, for every committed history: a feature that went
/// on without one and has not named it itself names it here, so that no feature
/// loses a pick in silence. A report the feature made keeps its words and gets
/// only the names it left out. Where there is none, how many picks the feature
/// was given is not known, so the lost ones are named and nothing is counted.
/// Welds make their own reports, and a report on a weld decides what of it is
/// exported: they are left alone.
fn say_lost_picks(result: &mut FeatureResult) {
    if result.error.is_some() || features::weld::is_weld_type(&result.feature_type) {
        return;
    }
    let Some(report) = &mut result.fulfilment else {
        let lost = result.unresolved.clone();
        let did_nothing = produced_names(result).is_empty() && result.removed.is_empty();
        result.note_lost_references(&[], &lost, if did_nothing { ", and the feature did nothing" } else { "" });
        return;
    };
    let mut named: Vec<String> = report.rejected.iter().map(|rejected| rejected.name.clone()).collect();
    for name in &result.unresolved {
        if let Some(at) = named.iter().position(|named| named == name) {
            named.swap_remove(at);
            continue;
        }
        // Its place in the count: one the report left open, else one it called
        // applied, else a new one.
        let times = |names: &[String]| names.iter().filter(|other| *other == name).count();
        let rejected = report.rejected.iter().filter(|rejected| rejected.name == *name).count();
        if times(&report.requested) <= times(&report.applied) + rejected {
            if let Some(at) = report.applied.iter().position(|applied| applied == name) {
                report.applied.remove(at);
            } else if !report.requested.is_empty() {
                report.requested.push(name.clone());
            }
        }
        report.rejected.push(Rejected::lost(name));
    }
}

/// Records the solid names a feature removed while adding no solid, and
/// forgets any name it made again.
fn note_emptied(result: &FeatureResult, emptied: &mut HashMap<String, String>) {
    for added in &result.added {
        emptied.remove(&added.name);
    }
    if result.error.is_none() && result.added.is_empty() {
        for name in &result.removed {
            emptied.insert(name.clone(), result.id.clone());
        }
    }
}

/// A feature that missed a name an earlier feature emptied is refused by
/// name: the solid it asks for is not there because a Boolean left nothing,
/// which no repair of the reference can fix.
fn refuse_emptied_references(result: &mut FeatureResult, emptied: &HashMap<String, String>) {
    if result.error.is_some() {
        return;
    }
    let missed: Vec<(&String, &String)> =
        result.unresolved.iter().filter_map(|name| emptied.get(name).map(|by| (name, by))).collect();
    if missed.is_empty() {
        return;
    }
    let listed = missed.iter().map(|(name, by)| format!("`{name}` (emptied by `{by}`)")).collect::<Vec<_>>().join(", ");
    let message = format!(
        "feature {} ({}) refers to a solid an earlier feature left empty: {listed}",
        result.id, result.feature_type
    );
    let refusal = crate::KernelRefusal::input(crate::KernelStage::Collect, "emptied_reference", message);
    let unresolved = std::mem::take(&mut result.unresolved);
    *result = FeatureResult::refuse(result.id.clone(), result.feature_type.clone(), refusal);
    result.unresolved = unresolved;
}

fn produced_names(result: &FeatureResult) -> Vec<String> {
    let mut names = Vec::new();
    for added in &result.added {
        names.push(added.name.clone());
        names.extend(added.face_names.iter().map(|(_, name)| name.clone()));
        names.extend(added.edge_names.iter().map(|(_, name)| name.clone()));
        // The un-keyed CONTAINER spellings (`{cap_base}_START` and the edge
        // names derived from it) are resolvable scene names — a model saved
        // before per-loop cap naming references them, and `resolve_face_group` /
        // `resolve_edge_group` answer. They are the name a dressup feature
        // actually stores, so they must version like any other produced name.
        names.extend(added.face_groups.iter().map(|(name, _)| name.clone()));
        names.extend(added.edge_groups.iter().map(|(name, _)| name.clone()));
    }
    names.extend(result.profiles.iter().map(|(name, _)| name.clone()));
    names.extend(result.frames.iter().map(|(name, _)| name.clone()));
    names.extend(result.axes.iter().map(|(name, _)| name.clone()));
    names.extend(result.paths.iter().map(|(name, _)| name.clone()));
    names.extend(result.points.iter().map(|(name, _)| name.clone()));
    names.extend(result.ports.iter().map(|(name, _)| name.clone()));
    // A component's id is a produced name: a reference to the component (a
    // COMPONENT-type selection in a descriptor) versions against its producer.
    names.extend(result.components.iter().map(|record| record.id.clone()));
    // A Pattern Component that placed instances produces its own id too: a
    // later pattern whose seed is this whole pattern (`seeds: ["APAT5"]`)
    // then re-runs when this one changes what it places.
    if result.components.iter().any(|record| record.pattern.as_ref().is_some_and(|p| p.pattern_id == result.id)) {
        names.push(result.id.clone());
    }
    names.extend(result.solid_aliases.iter().map(|(legacy, _)| legacy.clone()));
    names
}

// ===========================================================================
// The history loop
// ===========================================================================

/// Run a whole feature history incrementally: build the expression env once,
/// then walk the ordered features. A CLEAN feature (see the cache section above)
/// replays its cached result; a DIRTY one re-executes (its old outputs are freed
/// first). On a feature error, record it and HALT (abort-on-error);
/// errored results are never cached. Never panics.
pub fn execute_history(request: &HistoryRequest) -> HistoryResult {
    execute_history_observed(request, &mut |_| true)
}

/// The ids of the marked Split Face and Emboss features of `features`
/// ([`features::split_face::keeps_pieces`]): their pieces stay apart through
/// later booleans that do not cut them. Pieces any other feature names the
/// same way are out of scope and merge as before.
pub(crate) fn kept_piece_producers(features: &[FeatureDescriptor]) -> std::collections::BTreeSet<String> {
    features
        .iter()
        .filter(|feature| match canonical_type(feature.feature_type.trim()) {
            "SPF" => features::split_face::keeps_pieces(&feature.input_params),
            "EMB" => features::emboss::keeps_pieces(&feature.input_params),
            _ => false,
        })
        .map(|feature| extract_id(&feature.input_params))
        .collect()
}

/// A feature about to EXECUTE inside [`execute_history_observed`] — a dirty
/// one, not a cached replay (replays are instant and are not reported).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HistoryProgress<'a> {
    /// Zero-based position of the feature in the request.
    pub index: usize,
    /// The request's feature count.
    pub total: usize,
    pub id: &'a str,
    pub feature_type: &'a str,
}

/// [`execute_history`] with a progress observer. `observe` is called
/// immediately BEFORE each feature the run executes (cached replays are not
/// reported); returning `false` stops the run at that boundary — the feature
/// is not executed, nothing after it runs, and the result holds what was
/// built so far. The boundary is the only cooperative stop the kernel offers:
/// nothing inside a feature (a boolean, a blend, a sew) checks anything.
///
/// The cache bookkeeping is untouched by an early stop: the entries of the
/// features that did run are as valid as after a full run, and the entries of
/// the ones that did not were retained as parse-only exactly as under a
/// `stop_before_id`, so the next full run replays the former and executes the
/// latter.
pub fn execute_history_observed(
    request: &HistoryRequest,
    observe: &mut dyn FnMut(HistoryProgress<'_>) -> bool,
) -> HistoryResult {
    // A request made from a document saved before its features named their
    // faces the way they do now (a stored case, a script): its references
    // are brought over first, as on open.
    match naming_update::brought_over(request) {
        Some(updated) => history_pass(&updated, observe, None),
        None => history_pass(request, observe, None),
    }
}

pub mod weldment;

fn history_pass(
    request: &HistoryRequest,
    observe: &mut dyn FnMut(HistoryProgress<'_>) -> bool,
    solved: Option<links::Report>,
) -> HistoryResult {
    let fabrication_end = request.weldment.as_ref().is_none_or(|state| state.view == weldment::View::AsMachined);
    let projection = weldment::project(request);
    let request = projection.as_ref().ok().and_then(Option::as_ref).unwrap_or(request);
    let _plugin_scope = extension::enter(&request.plugins);
    // The Split Face and Emboss features whose pieces a later boolean keeps
    // apart: those saved with the `keepPieces` marker (face_merge.rs).
    let _kept_pieces = crate::face_merge::KeptProducersScope::enter(kept_piece_producers(&request.features));
    let deferred = parts_library::DeferStaleScope::enter(request.defer_stale_parts);
    // Part snapshots decoded once per run, however many instances place them.
    let _decodes = features::assembly_component::DecodeMemoScope::open();
    let env = Env::build(&request.expressions, &request.configurator)
        .unwrap_or_else(Env::poisoned);

    // Seed the kernel-resident parts library from the request block (document
    // load; resident-wins rules keep a stale block from undoing kernel-side
    // heals/refreshes — see parts_library.rs).
    parts_library::ingest(&request.parts_library);
    let prepared = match projection.as_ref() {
        Err(reason) => Err(reason.clone()),
        Ok(_) if solved.is_none() => links::members::prepare(request),
        Ok(_) => Ok(None),
    };
    let request = prepared.as_ref().ok().and_then(Option::as_ref).unwrap_or(request);
    if matches!(&prepared, Ok(Some(_))) { parts_library::ingest(&request.parts_library); }
    let second_pass = solved.is_some();
    let links = match solved {
        Some(report) => Ok(Some(report)),
        None => match &prepared {
            Err(message) => Err(message.clone()),
            Ok(_) => links::refresh(request, &env, None),
        },
    };

    // Entries whose feature was DELETED from the history die now. Their
    // consumers go dirty via the consumed-set equality check (the vanished names
    // drop out of the available set), so no changed-seeding is needed here.
    let request_ids: HashMap<String, ()> = request
        .features
        .iter()
        .map(|descriptor| (extract_id(&descriptor.input_params), ()))
        .collect();
    HISTORY_CACHE.with(|cache| {
        let mut cache = cache.borrow_mut();
        cache.retain(|id, entry| {
            let keep = request_ids.contains_key(id);
            if !keep {
                free_entry(entry);
            }
            keep
        });
    });

    let mut scene = SceneMap { namespace: component::component_namespace_of(&request.features, &request.parts_library), ..SceneMap::default() };
    let mut results = Vec::with_capacity(request.features.len());
    // Per-feature wall-clock timing, in run order (`web_time::Instant` — plain
    // `std::time::Instant` traps 'unreachable' on wasm32).
    let mut timings: Vec<(String, f64)> = Vec::with_capacity(request.features.len());
    // Names whose content changed this run (produced/removed by any re-executed
    // or invalidated feature) — the dirty wavefront.
    let mut changed: HashMap<String, ()> = HashMap::new();
    // Names available for reference so far this run (from clean AND dirty
    // features alike).
    let mut available: HashMap<String, ()> = HashMap::new();
    // Each available name -> the `output_version` of the feature that produced it
    // this run (walk order: a boolean that reuses its target name overwrites the
    // producer's version, so consumers depend on the boolean's version). Feeds
    // `feature_output_version` so cross-run reuse is decided by input CONTENT.
    let mut name_version: HashMap<String, u64> = HashMap::new();
    let mut seen_ids: HashMap<String, ()> = HashMap::new();

    // The declared connection points whose placement nothing the walk builds
    // can move, published BEFORE it so a SPLINE in the same document can
    // attach to one and a sketch can sit on its frame (`ports.rs` states the
    // rule and why this is the one deviation from tail-only resolution). Each
    // name carries the CONTENT VERSION of its declaration, so a consumer is
    // invalidated when the point moves.
    for (name, version) in ports::seed_history_run(request, &mut scene, &env) {
        available.insert(name.clone(), ());
        name_version.insert(name, version);
    }

    // SUPPRESSION: each feature that makes nothing this run because of a
    // suppressed feature -> the FIRST cause (itself, when its own `suppress`
    // holds), and the names those features made when they last ran in this
    // process -> the same cause. A reference to such a name resolves to
    // nothing without an error (`suppressed_references`).
    let mut suppressed: std::collections::BTreeMap<String, String> = std::collections::BTreeMap::new();
    let mut suppressed_names: HashMap<String, String> = HashMap::new();

    let total = request.features.len();
    // Each feature's inputParams text, and whether any feature
    // AFTER index i carries persistent data (an id-based reference this walk
    // cannot read), for the boolean feature's seam re-seat gate.
    let input_texts: Vec<String> = request.features.iter().map(|descriptor| descriptor.input_params.to_string()).collect();
    let mut persistent_after = vec![false; total + 1];
    for index in (0..total).rev() {
        persistent_after[index] = persistent_after[index + 1] || has_persistent_data(&request.features[index].persistent_data);
    }
    let later = later_features::LaterFeatures::of(request);
    for (index, descriptor) in request.features.iter().enumerate() {
        let id = extract_id(&descriptor.input_params);
        if let Err(error) = &links {
            results.push(FeatureResult::error(&id, &descriptor.feature_type, error));
            break;
        }
        // Editor stop-point: BEFORE this feature — the rest of the request is
        // parse-only (their cache entries were already retained above).
        if request.stop_before_id.as_deref() == Some(id.as_str()) {
            break;
        }
        // An empty or duplicated id cannot key a cache entry: execute plainly,
        // touching no cached state (a duplicate must not free the entry its
        // first occurrence just wrote).
        let cacheable = !id.is_empty() && seen_ids.insert(id.clone(), ()).is_none();
        // A feature whose `suppress` field holds makes nothing: it does not run,
        // its old entry dies like a dirty one's (so whatever read its outputs
        // re-runs), and the names it made join `suppressed_names`. A field that
        // cannot be evaluated is the feature's error, never a silent "off".
        let suppress = suppress_holds(descriptor, &env);
        if !matches!(suppress, Ok(false)) {
            let mut result = FeatureResult::empty(id.clone(), descriptor.feature_type.clone());
            if cacheable {
                if let Some(old) = HISTORY_CACHE.with(|cache| cache.borrow_mut().remove(&id)) {
                    for name in produced_names(&old.result) {
                        suppressed_names.entry(name).or_insert_with(|| id.clone());
                    }
                    free_entry(&old);
                    changed.extend(old.touched.iter().map(|(name, _)| (name.clone(), ())));
                }
            }
            match suppress {
                Err(error) => result.error = Some(error),
                Ok(_) => {
                    suppressed.insert(id.clone(), id.clone());
                    result.suppressed_by = Some(id.clone());
                }
            }
            let halt = result.error.is_some();
            results.push(result);
            timings.push((id.clone(), 0.0));
            if halt || request.stop_at_id.as_deref() == Some(id.as_str()) {
                break;
            }
            continue;
        }
        let fingerprint = descriptor_fingerprint(descriptor, &env);
        // Assemblies: an ACOMP instance's effective input includes its
        // parts-library entry's CONTENT (key/signature/document — not the
        // snapshot, so a self-heal does not dirty it), and a DIRTY entry
        // (refresh_library_entry) forces re-execution outright. A no-op for
        // every other feature type.
        let (fingerprint, library_dirty) =
            parts_library::mix_descriptor_fingerprint(descriptor, fingerprint);
        let mut consumed = scan_consumed(descriptor, &available);
        // A live feature reference consumes what the feature makes NOW, so a
        // pattern whose count changes re-runs every feature that refers to it.
        {
            let mut ids = Vec::new();
            feature_ref_ids(&descriptor.input_params, &mut ids);
            for id in ids {
                if let Some(outputs) = scene.feature_outputs.get(&id) {
                    consumed.extend(outputs.iter().filter(|name| scene.solids.contains_key(*name)).cloned());
                }
                consumed.insert(format!("{FEATURE_REF_PREFIX}{id}"));
            }
        }
        // The references this feature makes to a SUPPRESSED feature's outputs.
        // Their causes key the cache, so suppressing or restoring a feature
        // re-runs every feature that reads it, and a cached pass-through is
        // never replayed for a cause that has changed. Empty (and the cache
        // keys exactly as before) while nothing is suppressed.
        let suppressed_refs = if suppressed.is_empty() {
            Vec::new()
        } else {
            suppressed_references(&descriptor.input_params, &available, &suppressed, &suppressed_names)
        };
        for (_, cause) in &suppressed_refs {
            consumed.insert(format!("@suppressed:{cause}"));
        }
        // A boolean with an operation and no picked target runs into the
        // part's ONLY solid, which its descriptor never names
        // (`common::implicit_boolean_target`). It consumes every candidate
        // solid instead, so the cache re-runs it when that solid changes, is
        // renamed, or gains a sibling — and a NONE boolean is untouched.
        if features::common::wants_implicit_target(&descriptor.feature_type, &descriptor.input_params) {
            consumed.extend(features::common::implicit_target_candidates(&scene));
        }
        // A fitted weld reads the faces that meet along its seam, which its
        // descriptor never names: it re-runs when any resident body changes.
        if matches!(descriptor.feature_type.as_str(),"FRAME"|"FRAME.BEND"|"FRAME.PLATE") || features::weld::fits_joint_faces(descriptor) {
            consumed.extend(scene.solids.keys().cloned());
        }
        let reseat_references = if matches!(descriptor.feature_type.as_str(), "B" | "BOOLEAN") {
            seam_reseat_references(&consumed, &scene, &input_texts[index + 1..], persistent_after[index + 1])
        } else {
            None
        };
        // What the boolean may re-seat changes what it builds, so it keys the cache.
        let fingerprint = match &reseat_references {
            Some(names) => {
                use std::hash::{Hash, Hasher};
                let mut hasher = std::collections::hash_map::DefaultHasher::new();
                (fingerprint, "seam-reseat", names).hash(&mut hasher);
                hasher.finish()
            }
            None => fingerprint,
        };
        // A fillet that wraps sharp corners keeps a seam a later feature names
        // (`features::fillet`), so those later names key its cache too.
        let followed = later.after(index);
        let wrap_seam_references = features::fillet::wraps_corners(descriptor)
            .then(|| later_blend_references(&id, followed.texts()));
        let fingerprint = match &wrap_seam_references {
            Some(names) if !names.is_empty() => {
                use std::hash::{Hash, Hasher};
                let mut hasher = std::collections::hash_map::DefaultHasher::new();
                (fingerprint, "wrap-seams", names).hash(&mut hasher);
                hasher.finish()
            }
            _ => fingerprint,
        };
        let later_inputs = reseat_references.as_deref().or(wrap_seam_references.as_deref());
        // The references a seam rejoin reads (`FeatureContext::rejoin_references`)
        // change what the feature builds, so they key its cache too.
        let rejoin_references = followed.rejoin_texts()
            .map(|texts| rejoin_references(&id, &consumed, &scene, texts));
        // `None` (a feature saved with persistent data after it: never join)
        // keys apart from `Some` with no references (join freely).
        let fingerprint = match &rejoin_references {
            Some(names) if names.is_empty() => fingerprint,
            _ => {
                use std::hash::{Hash, Hasher};
                let mut hasher = std::collections::hash_map::DefaultHasher::new();
                (fingerprint, "seam-rejoin", &rejoin_references).hash(&mut hasher);
                hasher.finish()
            }
        };
        let rim_halves = rim_halves::of(request, descriptor);
        let fingerprint = if rim_halves {
            use std::hash::{Hash, Hasher};
            let mut hasher = std::collections::hash_map::DefaultHasher::new();
            (fingerprint, "rim-halves").hash(&mut hasher);
            hasher.finish()
        } else {
            fingerprint
        };
        // Followers that cannot be read key apart from every list that can:
        // the feature is built as cut, unwrapped, and says so.
        let unknown = followed == later_features::Followed::Unknown;
        let fingerprint = if unknown {
            use std::hash::{Hash, Hasher};
            let mut hasher = std::collections::hash_map::DefaultHasher::new();
            (fingerprint, "later-unknown").hash(&mut hasher);
            hasher.finish()
        } else {
            fingerprint
        };
        // A result carries its notes: one built while the off-centre note was off is not replayed while it is on, nor the other way round.
        let fingerprint = if brep_boolean::off_centre::enabled() {
            use std::hash::{Hash, Hasher};
            let mut hasher = std::collections::hash_map::DefaultHasher::new();
            (fingerprint, "off-centre-note").hash(&mut hasher);
            hasher.finish()
        } else {
            fingerprint
        };
        // So with the note of a lost cut.
        let fingerprint = if brep_boolean::lost_cut::enabled() {
            use std::hash::{Hash, Hasher};
            let mut hasher = std::collections::hash_map::DefaultHasher::new();
            (fingerprint, "lost-cut-note").hash(&mut hasher);
            hasher.finish()
        } else {
            fingerprint
        };
        // Merkle input hash over this feature + its consumed producers' versions.
        // Computed for EVERY feature (cacheable or not) so its produced names can
        // publish a version for downstream consumers.
        let output_version = feature_output_version(fingerprint, &consumed, &name_version);
        let clean = cacheable
            && !library_dirty
            && !request.force_rebuild.iter().any(|forced| forced == &id)
            && HISTORY_CACHE.with(|cache| {
                cache.borrow().get(&id).is_some_and(|entry| {
                    !entry.posed_externally
                        && entry.fingerprint == fingerprint
                        && entry.consumed == consumed
                        && consumed.iter().all(|name| !changed.contains_key(name))
                        // The cross-run clause: reuse only if the effective input
                        // content is byte-identical to what this entry was built
                        // from. Subsumes the three clauses above (they are hashed
                        // in); kept additively so the diff stays minimal and the
                        // handle-ownership / blast-radius paths are untouched.
                        && entry.output_version == output_version
                })
            });

        if clean {
            let mut result =
                HISTORY_CACHE.with(|cache| cache.borrow().get(&id).unwrap().result.clone());
            result.reused = true;
            scene.apply(&result);
            if let Some(cause) = &result.suppressed_by {
                suppressed.insert(id.clone(), cause.clone());
            }
            for name in produced_names(&result) {
                available.insert(name.clone(), ());
                // A clean feature's current version equals its cached one; publish
                // it so downstream consumers hash the SAME value they cached against.
                name_version.insert(name, output_version);
            }
            results.push(result);
            timings.push((id.clone(), 0.0)); // replayed, not re-executed
            // Editor stop-point: AFTER this feature.
            if request.stop_at_id.as_deref() == Some(id.as_str()) {
                break;
            }
            continue;
        }

        // Dirty: the old entry (if any) dies — its blast radius joins `changed`.
        let mut old_produced: Vec<String> = Vec::new();
        if cacheable {
            if let Some(old) = HISTORY_CACHE.with(|cache| cache.borrow_mut().remove(&id)) {
                if !suppressed_refs.is_empty() {
                    old_produced = produced_names(&old.result);
                }
                free_entry(&old);
                changed.extend(old.touched.iter().map(|(name, _)| (name.clone(), ())));
            }
        }

        // The observer's boundary: the feature is dirty and about to execute.
        if !observe(HistoryProgress {
            index,
            total,
            id: &id,
            feature_type: &descriptor.feature_type,
        }) {
            break;
        }

        // Anything left in the ledger by a DIRECT api call on this thread
        // (`move_faces_json`, an MCP edit) belongs to that call, not to the
        // feature about to run: drop it rather than attribute it wrongly.
        let _ = crate::take_crossing_repairs();
        let _ = crate::take_blend_notes();
        let _ = crate::take_blend_approximations(&[]);
        // The feature is ONE blend operation however many blend calls it
        // makes: none of them drops another's reports before the consume below.
        let blend_operation = crate::blend::BlendOperation::enter();
        let off_centre = brep_boolean::off_centre::OffCentreNotes::listen();
        let lost_cut = brep_boolean::lost_cut::LostCutNotes::listen();
        let feature_profile = crate::boolean::profile::Feature::begin();
        let feat_start = web_time::Instant::now();
        // A finishing cutter lives in solved assembly coordinates. Reserve its
        // normal cache slot here and populate it after every posed weld.
        let mut result = if descriptor.feature_type=="WELDMENT.CUT" {
            if request.features[index+1..].iter().any(|d| d.feature_type!="WELDMENT.CUT") {
                FeatureResult::error(&id, &descriptor.feature_type, "Keep weldment bores together at the end of history")
            } else {
                FeatureResult::empty(&id,&descriptor.feature_type)
            }
        } else if unknown && features::fillet::wraps_corners(descriptor) {
            // Wrapping could take away the sharp seam a follower named.
            let mut sharp = descriptor.clone();
            sharp.input_params["wrapCorners"] = serde_json::Value::Bool(false);
            execute_feature_with_later(&sharp, &env, &scene, None, None, rim_halves)
        } else {
            execute_feature_with_later(descriptor, &env, &scene, later_inputs, rejoin_references.as_deref(), rim_halves)
        };
        let feature_ms = feat_start.elapsed().as_secs_f64() * 1000.0;
        if !suppressed_refs.is_empty() {
            pass_through_suppressed(&mut result, &suppressed_refs, &suppressed, &suppressed_names);
            if let Some(cause) = &result.suppressed_by {
                suppressed.insert(id.clone(), cause.clone());
                for name in old_produced {
                    suppressed_names.entry(name).or_insert_with(|| cause.clone());
                }
            }
        }
        refuse_emptied_references(&mut result, &scene.emptied);
        if unknown && later_features::builds_by_followers(descriptor) {
            result.notes.push(later_features::UNKNOWN_NOTE.to_string());
        }
        feature_profile.finish(&id, feature_ms);
        timings.push((id.clone(), feature_ms));
        // A result the soundness acceptance REPAIRED rather than returned as
        // built says so on the feature that built it. Drained here, so a repair
        // made by any lane reaches the caller's report by one route instead of
        // each lane growing a channel of its own.
        result.notes.extend(
            crate::take_crossing_repairs()
                .into_iter()
                .map(|repair| repair.to_string()),
        );
        // What a blend that shipped says about its own wall (a station ladder
        // that ran out with its rails still off their carriers), by the same
        // route.
        result.notes.extend(crate::take_blend_notes());
        // Round walls of two bodies that are nearly one, where the Boolean's answer cannot be confirmed. A feature that was refused has said why.
        let off_centre = off_centre.take();
        let lost_cut = lost_cut.take();
        if result.error.is_none() {
            result.notes.extend(off_centre);
            result.notes.extend(lost_cut);
        }
        // A fillet wall that shipped short of its construction request says so
        // TYPED, on the body that carries it: ONE snapshot of the ledger read
        // against EVERY body this feature returned. A report whose wall no
        // returned body carries (a lane that refused, a body a later step
        // discarded) is dropped; a refused feature returns no body, so it
        // carries none. Attached before the result is cached, so a replay
        // carries the same typed reports.
        if crate::blend::blend_approximations_pending() {
            let solids: Vec<(String, crate::BrepSolid)> = result
                .added
                .iter()
                .filter_map(|added| crate::registered_solid_clone(added.handle).ok().map(|solid| (added.name.clone(), solid)))
                .collect();
            let bodies: Vec<(&str, &crate::BrepSolid)> = solids.iter().map(|(name, solid)| (name.as_str(), solid)).collect();
            result.approximations.extend(crate::take_blend_approximations(&bodies));
        }
        drop(blend_operation);
        // `halt` reflects the feature's OWN error only — a naming collision flags
        // the feature but does NOT truncate the history (the model still renders).
        let halt = result.error.is_some();
        let collisions_before = scene.name_collisions.len();
        scene.apply(&result);
        // Naming-contract guard: if applying this feature's output left two RESIDENT
        // solids sharing a face/edge name, surface it as the feature's error so the
        // operation trips its own tests + shows an error in the app (the hint points
        // at `common::namespace_copy_names`). Fresh path only — a cached replay
        // carries its collision error, if any, already.
        if result.error.is_none() && scene.name_collisions.len() > collisions_before {
            result.error = Some(name_collision_error(
                &scene.name_collisions[collisions_before..],
            ));
        }
        say_lost_picks(&mut result);

        // Kernel-owned topology metadata: every face/edge this feature produced
        // records its producer (the `_seedSourceFeatureMetadata` step, moved here).
        // Non-overwriting — faces propagated through a boolean keep their
        // original sourceFeatureId, matching the established seed semantics.
        if !id.is_empty() {
            let mut seed = serde_json::Map::new();
            seed.insert("sourceFeatureId".into(), serde_json::Value::String(id.clone()));
            for added in &result.added {
                for (_, face_name) in &added.face_names {
                    scene_metadata::merge_record(face_name, &seed, false);
                }
                for (_, edge_name) in &added.edge_names {
                    scene_metadata::merge_record(edge_name, &seed, false);
                }
            }
        }

        // Enrich every miss with the name that replaced it, when the miss looks
        // like the per-loop naming change (see `annotate_rename`).
        for name in &mut result.unresolved {
            *name = annotate_rename(&scene, name);
        }
        // The same hint on the typed report, in the same pass, so the two
        // lists never say different things about one miss.
        if let Some(fulfilment) = &mut result.fulfilment {
            for rejected in &mut fulfilment.rejected {
                rejected.name = annotate_rename(&scene, &rejected.name);
            }
        }

        let produced = produced_names(&result);
        for name in &produced {
            available.insert(name.clone(), ());
            changed.insert(name.clone(), ());
            // Publish this run's version for the name. Runs for cacheable AND
            // non-cacheable (empty/duplicate id) features alike — a non-cacheable
            // feature has no cache entry but its outputs still version their
            // downstream consumers correctly.
            name_version.insert(name.clone(), output_version);
        }
        for name in &result.removed {
            changed.insert(name.clone(), ());
        }

        if cacheable && !halt {
            let mut touched: HashMap<String, ()> =
                produced.into_iter().map(|name| (name, ())).collect();
            touched.extend(result.removed.iter().map(|name| (name.clone(), ())));
            HISTORY_CACHE.with(|cache| {
                let mut cache = cache.borrow_mut();
                cache.insert(
                    id.clone(),
                    CachedFeature {
                        // Even rejection depends on the rest of the suffix.
                        posed_externally: descriptor.feature_type=="WELDMENT.CUT",
                        fingerprint,
                        result: result.clone(),
                        consumed,
                        touched,
                        output_version,
                    },
                );
            });
        }

        results.push(result);
        if halt {
            break;
        }
        // Editor stop-point: AFTER this feature.
        if request.stop_at_id.as_deref() == Some(id.as_str()) {
            break;
        }
    }
    // Orphan GC: a parts-library entry whose last ACOMP instance is gone from
    // the request is dropped now (orphaned payloads never accumulate, the
    // request carries the FULL feature list even under a stop point, so
    // truncation cannot GC live entries).
    parts_library::gc_after_rebuild(request);
    // Assembly tail: solve the request's constraints against the just-built
    // scene and install the post-solve session the exported assembly ABI
    // serves. Unconditional, so a document without an `assembly` block
    // resets any stale session.
    let weld_poses = capture_weld_poses(request, &results, &scene);
    assembly::finish_history_run(request, &mut scene, &env);
    // A solve can change relative placement. Rebuild the affected library
    // definitions, then replay through the normal history cache so dependants
    // (including welds) and the published session use the same handles.
    if let Ok(Some(mut report)) = links {
        if results.iter().all(|r| r.error.is_none()) && request.assembly.as_ref().is_some_and(|a| !a.constraints.is_empty()) {
            match links::refresh(request, &env, Some(&scene)) {
                Ok(Some(after)) if !after.changed.is_empty() && !second_pass => {
                    return history_pass(request, observe, Some(after));
                }
                Ok(Some(after)) if after.changed.is_empty() => report = after,
                Ok(None) => {}
                other => {
                    let message = other.err().unwrap_or_else(|| "LINK placement did not settle after solve".into());
                    if let Some(r) = results.last_mut() { *r = FeatureResult::error(&r.id, &r.feature_type, message); }
                }
            }
        }
        for row in report.rows {
            if let Some(result) = results.iter_mut().find(|r| row["target"] == r.id) {
                if row["status"] == "BROKEN" {
                    result.notes.push(format!("{} BROKEN: using cached body", row["id"]));
                }
            }
        }
    }
    let mut moved_welds = pose_weld_outputs(request, &env, &mut results, &mut scene, weld_poses);
    // Replace a moved handle once, even for a succession of bores on one
    // prepared occurrence. Only the final body belongs in the solve report.
    for i in 0..results.len() {
        let r = &results[i];
        if r.feature_type!="WELDMENT.CUT" || r.suppressed_by.is_some() || r.error.is_some() { continue; }
        for (name,handle) in rebuild_weld(request, &env, &mut results, &mut scene, i) {
            moved_welds.retain(|(other,_)| *other!=name);
            moved_welds.push((name,handle));
        }
    }
    if results.iter().any(|result| result.feature_type=="WELDMENT.CUT" || features::weld::is_weld_type(&result.feature_type)) {
        assembly::publish_weld_scene(&scene, &moved_welds);
    }
    if fabrication_end { links::preparations::settle(request, &env, &scene); }
    // Wire-harness tail: route the block's connections over the ports and
    // spline segments the run published, and build the bundle solids. Its
    // solids ride an extra result so the display pipeline shows them through
    // the standard solid path. Runs AFTER the assembly solve so the bundles
    // are built against the posed scene.
    // Ports tail: resolve the declared-ports block against the FINISHED scene
    // (a port point may reference any geometry in the part, which is why this
    // runs here and not as a history feature) and publish every point. Before
    // the harness, which routes over what this published.
    let ports = ports::finish_history_run(request, &mut scene, &env);
    if let Some(result) = ports.result {
        results.push(result);
    }
    let harness = wire_harness::finish_history_run(request, &mut scene, &env);
    if let Some(result) = harness.result {
        results.push(result);
    }
    // PMI tail: resolve every view's annotations against the finished scene
    // (bundles and posed components included). Pure reads — never touches
    // the cache.
    let pmi = pmi::finish_history_run(request, &scene, &env);
    // Colour tail: every feature's Colour field, cached or not, into the side
    // map the view and the exports resolve (a recolour reruns nothing).
    colour::finish_history_run(request, &env, &mut results);
    HistoryResult {
        results,
        timings,
        wire_harness: harness.report,
        pmi,
        ports: ports.report,
        stale_parts: deferred.finish(),
    }
}

/// Per weld: its result index, the seam owner and its pre-solve pose (when the
/// seam belongs to a placed component), and, for each body a fitted bead was
/// fitted to, its owner and pre-solve pose (`None` for a body no component
/// owns, which the solve never moves).
type WeldPoses = Vec<(usize, Option<(String, crate::AffineTransform)>, Vec<Option<(String, crate::AffineTransform)>>)>;

fn capture_weld_poses(request: &HistoryRequest, results: &[FeatureResult], scene: &SceneMap) -> WeldPoses {
    let mut poses = Vec::new();
    // Flexible occurrences are expanded by solver preparation, after capture.
    // Their snapshot-local solved frames describe the geometry already built.
    let mut owner_poses: HashMap<String, crate::AffineTransform> = HashMap::new();
    for (id, record) in scene.components.iter().chain(scene.occurrences.iter()) {
        owner_poses.insert(id.clone(), record.transform);
        for (path, local) in &record.nested_poses {
            if let Ok(pose) = component::compose(&record.transform, local) {
                owner_poses.insert(format!("{id}:{path}"), pose);
            }
        }
    }
    let mut inherited: HashMap<String, (String, crate::AffineTransform)> = HashMap::new();
    for (index, result) in results.iter().enumerate() {
        if !features::weld::is_weld_type(&result.feature_type) || result.error.is_some() { continue; }
        let Some(feature) = request.features.get(index) else { continue; };
        let Some(seam) = result.weld_source_seam.clone()
            .or_else(|| features::common::first_reference_name(feature.input_params.get("seam"))) else { continue; };
        let owner = inherited.get(&seam).cloned().or_else(|| {
            owner_poses.iter().filter(|(id, _)| seam.starts_with(&format!("{id}:")))
                .max_by_key(|(id, _)| id.len()).map(|(id, pose)| (id.clone(), *pose))
        });
        let mut joints: Vec<_> = result.weld_joint_solids.iter().map(|solid| {
            owner_poses.iter().filter(|(id, _)| solid.starts_with(&format!("{id}:")))
                .max_by_key(|(id, _)| id.len()).map(|(id, pose)| (id.clone(), *pose))
        }).collect();
        // A fitted bead must also stay clear of every other body: any owner the
        // solve moves re-checks it. (A weld that found no corner is posed
        // rigidly; it fits on the next run, from the poses the solve writes back.)
        if !joints.is_empty() {
            let mut others: Vec<_> = owner_poses.iter().map(|(id, pose)| Some((id.clone(), *pose))).collect();
            others.sort_by(|a, b| a.as_ref().map(|(id, _)| id).cmp(&b.as_ref().map(|(id, _)| id)));
            joints.extend(others);
        }
        if let Some((owner, pose)) = &owner {
            for (name, _) in &result.paths { inherited.insert(name.clone(), (owner.clone(), *pose)); }
            // A member prepared in context moves with its own component, not
            // with the seam's owner.
            for added in result.added.iter().filter(|added| !scene.weld_prepared.contains_key(&added.name)) {
                for (_, name) in &added.edge_names { inherited.insert(name.clone(), (owner.clone(), *pose)); }
            }
        }
        if owner.is_some() || !joints.is_empty() {
            poses.push((index, owner, joints));
        }
    }
    poses
}

fn solved_owner_pose(scene: &SceneMap, owner: &str) -> Option<crate::AffineTransform> {
    scene.occurrences.get(owner).or_else(|| scene.components.get(owner))
        .map(|record| record.transform).or_else(|| {
            let (id, path) = owner.split_once(':')?;
            let record = scene.components.get(id)?;
            component::compose(&record.transform, record.nested_poses.get(path)?).ok()
        })
}

/// The rigid motion the solve gave an owner (identity for a body no
/// component owns, which the solve never moves).
fn owner_delta(scene: &SceneMap, owner: Option<&(String, crate::AffineTransform)>) -> Option<crate::AffineTransform> {
    match owner {
        None => crate::AffineTransform::new(IDENTITY_POSE).ok(),
        Some((owner, before)) => {
            let after = solved_owner_pose(scene, owner)?;
            before.rigid_inverse().and_then(|inverse| component::compose(&after, &inverse)).ok()
        }
    }
}

const IDENTITY_POSE: [f64; 16] = [1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1., 0., 0., 0., 0., 1.];

fn same_motion(a: &crate::AffineTransform, b: &crate::AffineTransform) -> bool {
    a.elements.iter().zip(b.elements.iter()).all(|(x, y)| (x - y).abs() <= 1e-9 * (1.0 + x.abs().max(y.abs())))
}

/// Rebuild a fitted weld against the solved scene: its joint faces moved apart,
/// so a rigid pose of the old bead would no longer sit in the corner. The old
/// outputs leave the scene and the cache; the rebuilt result is not cached, so
/// the next run builds it again from the authored poses and solves.
fn withdraw_weld(results: &mut [FeatureResult], scene: &mut SceneMap, index: usize) {
    let result = &mut results[index];
    for (name, _) in &result.points { scene.points.remove(name); }
    for (name, _) in &result.paths { scene.paths.remove(name); }
    for (name, _) in &result.frames { scene.frames.remove(name); }
    // A body it prepared goes back to the body it was cut from (a component
    // member to its component's own body, which the solve posed): the
    // rebuild cuts that, so it never cuts twice.
    scene.restore_prepared(&result.id);
    let mut removal = FeatureResult::empty("", "");
    removal.removed = result.added.iter()
        .filter(|added| scene.solids.get(&added.name) == Some(&added.handle))
        .map(|added| added.name.clone()).collect();
    scene.apply(&removal);
    // The cache entry stays and keeps owning the weld: it no longer holds the
    // freed bead, takes the rebuilt one in `rebuild_weld`, and never replays.
    if !parts_library::in_isolated_run() {
        HISTORY_CACHE.with(|cache| {
            if let Some(entry) = cache.borrow_mut().get_mut(&result.id) {
                entry.result.added.clear();
                entry.posed_externally = true;
            }
        });
    }
    for added in result.added.drain(..) { crate::free_registered_solid(added.handle); }
}

fn rebuild_weld(request: &HistoryRequest, env: &Env, results: &mut [FeatureResult], scene: &mut SceneMap, index: usize) -> Vec<(String, u32)> {
    let descriptor = &request.features[index];
    let mut fresh = if descriptor.feature_type == "WELDMENT.CUT"
        && !features::common::reference_names(descriptor.input_params.get("deposits")).is_empty()
    {
        // Only the solved results can establish deposit ownership. Never
        // infer it from a target name or accept it from a saved parameter.
        features::weldment_cut::with_deposits(descriptor, env, scene, &results[..index])
    } else {
        execute_feature(descriptor, env, scene)
    };
    let result = &mut results[index];
    if let Some(error) = &fresh.error {
        let named = fresh.zero_length_named(format!("weld placement after the assembly solve: {error}"));
        fresh.error = Some(named);
        for added in fresh.added.drain(..) { crate::free_registered_solid(added.handle); }
    }
    scene.apply(&fresh);
    // The weld's cache entry owns the rebuilt bead, so the next invalidation
    // or `clear_history_cache` frees it. A weld with no entry (duplicate id,
    // isolated run) is owned as the walk owns it.
    if !parts_library::in_isolated_run() {
        HISTORY_CACHE.with(|cache| {
            if let Some(entry) = cache.borrow_mut().get_mut(&fresh.id) {
                entry.result = fresh.clone();
                entry.posed_externally = true;
            }
        });
    }
    let moved = fresh.added.iter().map(|added| (added.name.clone(), added.handle)).collect();
    *result = fresh;
    moved
}

fn pose_weld_outputs(request: &HistoryRequest, env: &Env, results: &mut [FeatureResult], scene: &mut SceneMap, weld_poses: WeldPoses) -> Vec<(String, u32)> {
    // Pose only weld-owned outputs. Never replay unrelated history or observers.
    let mut moved_welds = Vec::new();
    // A fitted weld whose seam or joint bodies a later feature consumed cannot
    // be rebuilt against the final scene: it keeps the rigid pose. Decided
    // before any weld is withdrawn, so a chained seam still reads as resident.
    let rebuildable: Vec<bool> = weld_poses.iter().map(|(index, _, _)| {
        let result = &results[*index];
        // A groove or lap weld is placed from a face, a fillet from an edge or path.
        let seam = result.weld_source_seam.as_deref()
            .is_some_and(|seam| scene.resolve_edge(seam).is_some() || scene.resolve_path(seam).is_some()
                || !scene.resolve_face_group(seam).is_empty());
        // A face of a member the weld prepared in context may be cut away
        // (a groove with no root face); it is back once the member is
        // restored for the rebuild.
        let prepared = scene.weld_prepared.values().any(|chain| chain.iter().any(|link| link.weld == result.id));
        let resident = result.added.iter().all(|added| {
            scene.solids.get(&added.name) == Some(&added.handle) ||
                scene.weld_prepared.get(&added.name).is_some_and(|chain| chain.iter().any(|link| link.prior == added.handle))
        });
        resident && (seam || prepared) && result.weld_joint_solids.iter().all(|solid| scene.solids.contains_key(solid))
    }).collect();
    let rebuilds = {
        let eligible: HashMap<_, _> = weld_poses.iter().zip(&rebuildable)
            .filter(|(_, eligible)| **eligible)
            .map(|((index, _, _), _)| (results[*index].id.as_str(), *index)).collect();
        let mut later_cuts = HashMap::<&str, Vec<&str>>::new();
        for chain in scene.weld_prepared.values() {
            for pair in chain.windows(2) {
                later_cuts.entry(&pair[0].weld).or_default().push(&pair[1].weld);
            }
        }
        let identity = crate::AffineTransform { elements: IDENTITY_POSE };
        let moved = |owner| owner_delta(scene, owner).is_some_and(|delta| !same_motion(&delta, &identity));
        let mut rebuilds = BTreeSet::new();
        for (index, owner, joints) in &weld_poses {
            let id = results[*index].id.as_str();
            if !eligible.contains_key(id) || joints.is_empty() ||
                !(moved(owner.as_ref()) || joints.iter().any(|joint| moved(joint.as_ref()))) {
                continue;
            }
            let mut pending = vec![id];
            let mut chain = BTreeSet::new();
            while let Some(weld) = pending.pop() {
                let Some(&index) = eligible.get(weld) else {
                    chain.clear();
                    break;
                };
                if chain.insert(index) {
                    pending.extend(later_cuts.get(weld).into_iter().flatten().copied());
                }
            }
            rebuilds.extend(chain);
        }
        rebuilds
    };
    for (index, owner, _) in weld_poses {
        if rebuilds.contains(&index) {
            continue;
        }
        let Some((owner, before)) = owner else { continue; };
        let Some(after) = solved_owner_pose(scene, &owner) else { continue; };
        if before.elements == after.elements { continue; }
        let delta = before.rigid_inverse().and_then(|inverse| component::compose(&after, &inverse));
        let result = &mut results[index];
        // A body it prepared stays with what it was cut from: a component
        // member already moved with its component, any other body never moves.
        let members: Vec<String> = scene.weld_prepared.iter()
            .filter(|(_, chain)| chain.iter().any(|link| link.weld == result.id)).map(|(name, _)| name.clone()).collect();
        let posed = delta.and_then(|delta| features::weld::pose(result, delta, &members));
        if let Err(error) = posed {
            let named = result.zero_length_named(format!("weld placement: {error}"));
            result.error = Some(named);
            for (name, _) in &result.points { scene.points.remove(name); }
            for (name, _) in &result.paths { scene.paths.remove(name); }
            for (name, _) in &result.frames { scene.frames.remove(name); }
            result.frames.clear();
            result.points.clear();
            result.paths.clear();
            // Remove failed geometry from the scene, result and its owning cache.
            // A body it prepared goes back to the body it was cut from.
            scene.restore_prepared(&result.id);
            let mut removal = FeatureResult::empty(&result.id, &result.feature_type);
            removal.removed = result.added.iter()
                .filter(|added| scene.solids.get(&added.name) == Some(&added.handle))
                .map(|added| added.name.clone()).collect();
            scene.apply(&removal);
            if !parts_library::in_isolated_run() {
                HISTORY_CACHE.with(|cache| { cache.borrow_mut().remove(&result.id); });
            }
            for added in result.added.drain(..) { crate::free_registered_solid(added.handle); }
            continue;
        }
        // A consumed bead stays consumed; its cache-owned handle is still posed.
        let mut published = result.clone();
        published.added.retain(|added| scene.solids.get(&added.name) == Some(&added.handle));
        // Only names it still holds are re-published: a body a later weld
        // prepared again is that weld's now, and stays in the scene.
        published.removed.retain(|name| published.added.iter().any(|added| &added.name == name));
        scene.apply(&published);
        moved_welds.extend(published.added.iter().map(|added| (added.name.clone(), added.handle)));
        let cacheable = !parts_library::in_isolated_run() && !result.id.is_empty() && !request.features[..index].iter()
            .any(|feature| extract_id(&feature.input_params) == result.id);
        if cacheable {
            HISTORY_CACHE.with(|cache| {
                if let Some(entry) = cache.borrow_mut().get_mut(&result.id) {
                    entry.result = result.clone();
                    entry.posed_externally = true;
                }
            });
        }
    }
    // Withdraw later cuts first so no live chain refers to a freed body.
    for &index in rebuilds.iter().rev() {
        withdraw_weld(results, scene, index);
    }
    for index in rebuilds {
        moved_welds.extend(rebuild_weld(request, env, results, scene, index));
    }
    moved_welds.retain(|(name, handle)| scene.solids.get(name) == Some(handle));
    moved_welds
}

// ===========================================================================
// wasm boundary
// ===========================================================================

/// A part document as a run request. Its annotations, wire harness, weldment
/// stage and connection points are left out where they cannot be read: a part
/// with annotations or a weldment stage of a newer version is still built and
/// shown. What may not go on without them asks first (the host's exports).
pub(crate) fn request_of(document: &serde_json::Value) -> Result<HistoryRequest, serde_json::Error> {
    let mut document = document.clone();
    if let Some(blocks) = document.as_object_mut() {
        blocks.retain(|key, block| !matches!(key.as_str(), "pmi" | "wireHarness" | "weldment" | "ports") || aside::block_reads(key, block));
        blocks.retain(|key, block| !aside::empty_misfit(key, block));
    }
    serde_json::from_value(document)
}

/// Deserialize a history request, run it, and serialize the per-feature results.
/// The handles in the result are `u32`s the caller tessellates / pulls names
/// from via the existing `*_handle` wasm exports.
#[wasm_bindgen]
pub fn execute_history_json(request_json: &str) -> Result<String, JsValue> {
    let bad = |error: serde_json::Error| JsValue::from_str(&format!("execute_history_json: bad request: {error}"));
    let mut request: HistoryRequest = serde_json::from_str(request_json).map_err(bad)?;
    // A document saved before its features named their faces the way they do
    // now: its stored references are brought over first, as on open.
    if request.naming_version < naming_update::NAMING_VERSION && request.features.iter().any(|f| naming_update::covers_feature_type(&f.feature_type)) {
        let mut document: serde_json::Value = serde_json::from_str(request_json).map_err(bad)?;
        naming_update::update_face_names(&mut document);
        request = serde_json::from_value(document).map_err(bad)?;
    }
    let result = execute_history(&request);
    serde_json::to_string(&result).map_err(|error| JsValue::from_str(&error.to_string()))
}








