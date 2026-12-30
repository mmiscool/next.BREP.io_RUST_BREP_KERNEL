//! STEP Part 21 import for NURBS and analytic surfaces, assemblies, and PMI.
//!
//! The importer reconstructs and validates BREP topology. Analytic carriers are
//! converted to NURBS sized to the face bounds. Seam edges occupy opposite
//! parameter boundaries, and collapsed pole bounds become degenerate edges so
//! faces close and integrate correctly.
//!
//! Pcurves are DERIVED, by projecting each edge onto its carrier; a
//! `SURFACE_CURVE`/`SEAM_CURVE` bundle contributes only its 3D curve.
//!
//! [`supplied`] can read the bundle's `PCURVE` associations instead and seat
//! the vendor's own stated trim, and does so correctly, but it is OFF unless
//! `BREP_SUPPLIED_PCURVES=1`. Not caution — measurement. Preferring a supplied
//! pcurve helps only where the edge's 3D curve has drifted off its own carrier,
//! and nothing distinguishes that case from the ones where it hurts: our own
//! exporter writes exact analytic 3D curves with fitted pcurves, so seating the
//! fit cost a round trip through our writer a factor of 4800 in volume
//! fidelity. See `supplied::supplied_pcurves_enabled` for the full derivation.

use crate::topology::{
    BrepSolid, CoedgeRecord, EdgeRecord, FaceRecord, LoopRecord, ShellRecord, VertexRecord,
};
use crate::{
    build_pcurve_on_surface_range, make_arc, make_extrusion, make_hyperbola, make_line,
    make_parabola, make_plane, make_revolution, offset_surface, transform_brep, AffineTransform,
    KernelRefusal, NurbsCurve, NurbsSurface, Vec3, Vec4,
};
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};
use std::collections::VecDeque;

const TAU: f64 = std::f64::consts::TAU;

/// The name the Parasolid translator gives a tolerant vertex's VERTEX_POINT,
/// followed by the tolerance in mm. STEP has no vertex tolerance; a loop that
/// opens at such a vertex by no more than it is closed there (Parasolid's
/// tolerant vertex lies within its tolerance of every curve meeting it).
pub(crate) const VERTEX_TOLERANCE_NAME: &str = "Parasolid vertex tolerance mm ";

mod args;
mod closed_trim;
mod held_balls;
pub use held_balls::{choose_ball_holds, may_choose_ball_holds, BallHolds, BALL_HOLDS_PARAM};
use args::arg;
pub(crate) mod parse;
mod supplied;
mod bodies;
mod assembly;
mod assembly_pmi;
mod mapped;
mod builder;
pub(crate) use builder::brep_with_voids_volume_tolerance;
mod cusp_void;
mod void_ring_contact;
pub(crate) use cusp_void::cusp_void_volume_floor;
mod geometry;
mod styles;
mod pmi;
mod precision;
mod trim_readings;
mod tessellated;

use crate::appearance::{BodyAppearance, ImportedColor};
use parse::*;
use supplied::*;
use bodies::*;
use mapped::*;
use builder::*;
use geometry::*;
use styles::*;
pub use assembly::{
    read_step_assembly, read_step_assembly_outline, StepAssembly, StepAssemblyOutline, StepOccurrence,
    StepProduct,
};
pub use assembly_pmi::{occurrence_ref_parts, rewrite_occurrence_refs, OCCURRENCE_REF_PREFIX};
pub use mapped::StepMappedItemError;
pub use pmi::{read_step_pmi, read_step_pmi_report};
pub use precision::STATED_PRECISION_INCONSISTENCY_RATIO;
pub use trim_readings::{
    import_step_trim_readings, StepBodyTrimReadings, StepEdgeReading, StepFaceReading,
    StepSuppliedTrim, StepTrimReadings,
};
pub(crate) use pmi::decode_step_text as decode_step_text_for_tests;

pub(crate) fn clamped_boundary_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_STEP_CLAMPED_BOUNDARY", true)
}


// ---------------------------------------------------------------------------
// Topology assembly
// ---------------------------------------------------------------------------

/// Why one body did not import: the builders' legacy text, or a TYPED refusal
/// from the one gate that mints one today, the shell-closure gate
/// (`builder/closure.rs`). The class rides to the feature boundary through
/// [`import_step_bodies`]; every other producer inside the importer still
/// returns text and is preserved verbatim (typed-refusal plan, item 1).
#[derive(Clone, Debug, PartialEq)]
pub enum StepBodyError {
    Text(String),
    Refused(crate::KernelRefusal),
}

impl StepBodyError {
    /// The human text either way — the refusal's own message, verbatim.
    pub fn message(&self) -> &str {
        match self {
            Self::Text(text) => text,
            Self::Refused(refusal) => &refusal.message,
        }
    }

    /// Whether this is the shell-closure gate's refusal
    /// (`RefusalClass::UnsoundResult { defect: SoundnessDefect::VectorArea }`,
    /// `builder/closure.rs`): the one typed class the body lanes treat as a
    /// REFUSED body rather than a body that failed to build. Every other
    /// producer that went typed on 2026-10-03 (the pinched-vertex split, the
    /// `BREP_WITH_VOIDS` certifications, the post-build validation) keeps the
    /// outcome its text had: counted in `failed`, skipped on an opportunistic
    /// surface-model sheet, never a whole-file refusal.
    pub fn closure_refusal(&self) -> bool {
        matches!(
            self,
            Self::Refused(crate::KernelRefusal {
                class: crate::RefusalClass::UnsoundResult {
                    defect: crate::SoundnessDefect::VectorArea,
                    ..
                },
                ..
            })
        )
    }

    /// The same error with its text rewritten by `f`, the class untouched.
    pub fn with_context(self, f: impl FnOnce(&str) -> String) -> Self {
        match self {
            Self::Text(text) => Self::Text(f(&text)),
            Self::Refused(refusal) => Self::Refused(refusal.with_message(f)),
        }
    }
}

impl From<String> for StepBodyError {
    fn from(text: String) -> Self {
        Self::Text(text)
    }
}

impl From<&str> for StepBodyError {
    fn from(text: &str) -> Self {
        Self::Text(text.to_string())
    }
}

impl From<crate::KernelRefusal> for StepBodyError {
    fn from(refusal: crate::KernelRefusal) -> Self {
        Self::Refused(refusal)
    }
}

impl std::fmt::Display for StepBodyError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.write_str(self.message())
    }
}

/// Public entry: parse a STEP Part 21 document and return one `BrepSolid` per
/// MANIFOLD_SOLID_BREP, FACETED_BREP, or certified BREP_WITH_VOIDS. Every
/// returned solid passes `validate()` and closes its shells' vector area to
/// the import's bar; a file with a body the closure gate refuses is refused
/// as a whole (see [`import_step_bodies`]).
pub fn import_step(text: &str) -> Result<Vec<BrepSolid>, String> {
    Ok(import_step_with_appearance(text)?.0)
}

/// Read the file's placed solid occurrences as a single regularized set.
/// Independent components keep their own shells. Overlapping components are
/// united by the same operation used for other solid sets.
pub fn import_step_solid_set(text: &str) -> Result<BrepSolid, StepBodyError> {
    args::boundary(|| import_step_solid_set_inner(text))
}

fn import_step_solid_set_inner(text: &str) -> Result<BrepSolid, StepBodyError> {
    let mut solids = import_step_bodies(text)?.solids;
    match solids.as_slice() {
        [] => Err(StepBodyError::Text("step_import: the file holds no solid".into())),
        [_] => Ok(solids.remove(0)),
        _ if solids.iter().all(|solid| solid.kind.is_solid()) => {
            let united = crate::boolean_operation_nary(&solids, crate::BooleanOperation::Union)?;
            Ok(kept_apart(&solids, united))
        }
        _ => Err(KernelRefusal::unsupported(
            crate::KernelStage::Collect, "step_solid_set", "step_import: multiple sheets have no solid union",
        ).into()),
    }
}

/// `BREP_STEP_SOLID_SET_KEEP_APART` (default on; `check` reads both and
/// keeps the union): components the union left as they were read are
/// returned as they were read. When the union of the file's solids keeps every
/// shell they hold and no two of them have an intersection with any shell, no
/// two share interior or a face: the set is those solids side by side, and the
/// union's own clean-up of a component nothing touched (a merge of two of its
/// faces, say) is a change the file never asked for. Else the union, and the
/// union for a file of more than [`KEPT_APART_MOST`] solids (the proof takes
/// an intersection per pair).
fn kept_apart(solids: &[BrepSolid], united: BrepSolid) -> BrepSolid {
    kept_apart_in(crate::mode_switch!("BREP_STEP_SOLID_SET_KEEP_APART", true), solids, united)
}

/// The most solids [`kept_apart`] reads apart.
const KEPT_APART_MOST: usize = 8;

/// [`kept_apart`] in the given `mode`.
fn kept_apart_in(mode: crate::env_read::Mode, solids: &[BrepSolid], united: BrepSolid) -> BrepSolid {
    if mode == crate::env_read::Mode::Off {
        return united;
    }
    let shells: usize = solids.iter().map(|solid| solid.shells.len()).sum();
    if united.shells.len() != shells || solids.len() > KEPT_APART_MOST {
        return united;
    }
    for (index, first) in solids.iter().enumerate() {
        for second in &solids[index + 1..] {
            match crate::boolean_operation(first, second, crate::BooleanOperation::Intersect, &Default::default()) {
                Ok(common) if common.shells.is_empty() => {}
                _ => return united,
            }
        }
    }
    let volume = |solid: &BrepSolid| brep_topology::solid_mass_properties(solid).ok().map(|props| props.volume);
    let side_by_side = solids[1..].iter().fold(solids[0].clone(), |set, solid| crate::concatenate_disjoint_solids(&set, solid));
    if mode == crate::env_read::Mode::Check {
        let faces = |solid: &BrepSolid| solid.shells.iter().map(|shell| shell.faces.len()).sum::<usize>();
        let (whole, parts) = (volume(&united), volume(&side_by_side));
        if faces(&united) != faces(&side_by_side) || whole.map(f64::to_bits) != parts.map(f64::to_bits) {
            eprintln!(
                "step_import.solid_set_keep_apart CHANGE: union {} faces volume {whole:?}, as read {} faces volume {parts:?}",
                faces(&united),
                faces(&side_by_side),
            );
        }
        return united;
    }
    side_by_side
}

/// [`import_step_with_appearance`] with the error TYPED: the lane the IMPORT3D
/// feature uses, so a refused body reaches the app as a class and not only as
/// text.
///
/// **A refused body refuses the import.** `collect_step_solids` skips a body
/// that failed to build and returns the rest, counting it in `failed`, and
/// until 2026-09-30 this entry point returned those bodies as a success —
/// the count and the first error never left `ImportedBodies`, so a file with
/// a body the importer could not build imported SILENTLY short. A body the
/// closure gate refuses is a body the file describes and the kernel declines
/// to certify, and returning the others as the file's contents would be the
/// partial result the typed-refusal plan rules out ("partial geometry is not a
/// successful result"). The feature has no per-body typed slot to say "five
/// of seven" (`Fulfilment::rejected` is a closed selection-resolution kind),
/// so the whole import is refused with the first body's class and a message
/// naming every refused body; the report lane ([`import_step_report`]) keeps
/// returning the bodies that did build beside the refusals, for tools that
/// want to read them. Bodies that fail with TEXT keep the pre-2026-09-30
/// behaviour (skipped, the rest returned), with a notice naming the missing
/// bodies' count and first reason.
pub fn import_step_bodies(text: &str) -> Result<ImportedStep, StepBodyError> {
    args::boundary(|| import_step_bodies_inner(text, BallHolds::default()))
}

/// [`import_step_bodies`] with the ball faces read as `holds` says, the
/// [`BallHolds`] stored with the feature ([`BALL_HOLDS_PARAM`]). A list that is
/// not for this text, that this version does not know, or that names a face the
/// bodies do not have, changes nothing: the
/// file is read without it and the first body says so.
pub fn import_step_bodies_as_chosen(text: &str, holds: &serde_json::Value) -> Result<ImportedStep, StepBodyError> {
    let stored = BallHolds::stored(holds, text);
    let (holds, dropped) = match stored {
        Ok(holds) => (holds, None),
        Err(why) => (BallHolds::default(), Some(held_balls::not_replayed(why))),
    };
    let mut imported = args::boundary(|| import_step_bodies_inner(text, holds))?;
    imported.approximations.extend(dropped.map(|note| (0, note)));
    Ok(imported)
}

fn import_step_bodies_inner(text: &str, balls: BallHolds) -> Result<ImportedStep, StepBodyError> {
    // The trim readings feed only the report's diagnostics, which this lane
    // never builds.
    let imported = bodies::collect_step_solids_dropping_readings(text, balls)?;
    if imported.holds_missing {
        let mut plain = import_step_bodies_inner(text, BallHolds::default())?;
        plain.approximations.push((0, held_balls::not_replayed("a face it names is not in the bodies")));
        return Ok(plain);
    }
    if let Some(first) = imported.refused_bodies.first() {
        let others = imported.refused_bodies.len() - 1;
        let refusal = if others == 0 {
            first.clone()
        } else {
            let rest: Vec<String> = imported.refused_bodies[1..]
                .iter()
                .map(|refusal| refusal.message.clone())
                .collect();
            first.clone().with_message(|message| {
                format!("{message} And {others} more: {}", rest.join(" "))
            })
        };
        return Err(StepBodyError::Refused(refusal.with_message(|message| {
            format!(
                "{} of {} bodies refused as open; {}",
                imported.refused_bodies.len(),
                imported.solids.len() + imported.failed,
                message
            )
        })));
    }
    if imported.solids.is_empty() {
        // A file whose only bodies are
        // open SHELL_BASED_SURFACE_MODEL shells, which the solid lane skips,
        // reads as those sheets (`BodyKind::Sheet`), as the Parasolid and IGES
        // lanes already read theirs. Until 2026-11-26 such a file was refused as
        // having no body (step-conformance's bowl_01: five faces of a revolved
        // bowl). A file with any solid, or any body
        // that failed, is unchanged; so is a sheet read that fails or refuses.
        if imported.failed == 0 && imported.sheets_skipped > 0 {
            if let Ok(sheets) = bodies::collect_step_solids_with(text, true, false) {
                if sheets.failed == 0 && sheets.refused_bodies.is_empty() && !sheets.solids.is_empty() {
                    return Ok(ImportedStep {
                        solids: sheets.solids,
                        appearances: sheets.appearances,
                        approximations: Vec::new(),
                        edge_replacement_notice: sheets.edge_replacements.notice(),
                        missing_body_notice: None,
                        placement_notice: None,
                    });
                }
            }
        }
        // A file of AP242 tessellated solids and no B-rep body at all reads as
        // polyhedra; a B-rep body that failed keeps its own error.
        let entities = parse_data_section(text).map_err(StepBodyError::Text)?;
        let brep = entities.values().any(|e| e.has("MANIFOLD_SOLID_BREP") || e.has("FACETED_BREP") || e.has("BREP_WITH_VOIDS"));
        let solids = if brep || imported.failed > 0 {
            Vec::new()
        } else {
            tessellated::tessellated_solids(&entities, derive_length_scale_mm(&entities)).map_err(StepBodyError::Text)?
        };
        if !solids.is_empty() {
            let appearances = solids.iter().map(|_| BodyAppearance::default()).collect();
            return Ok(ImportedStep {
                solids,
                appearances,
                approximations: Vec::new(),
                edge_replacement_notice: None,
                missing_body_notice: None,
                placement_notice: None,
            });
        }
        return Err(StepBodyError::Text(imported.first_error.unwrap_or_else(|| {
            "step_import: no MANIFOLD_SOLID_BREP/FACETED_BREP/BREP_WITH_VOIDS body imported (unsupported or invalid representation)"
                .into()
        })));
    }
    let approximations = imported
        .closure_notes
        .iter()
        .enumerate()
        .filter_map(|(index, note)| note.approximation().map(|a| (index, a.clone())))
        .chain(imported.ball_sides)
        .collect();
    let missing_body_notice = imported.missing_bodies.notice(imported.solids.len());
    Ok(ImportedStep {
        solids: imported.solids,
        appearances: imported.appearances,
        approximations,
        edge_replacement_notice: imported.edge_replacements.notice(),
        missing_body_notice,
        placement_notice: imported.placement_notice,
    })
}

/// What [`import_step_bodies`] returns: the bodies, their colours, and the
/// typed approximations the closure gate attached to some of them.
#[derive(Clone, Debug)]
pub struct ImportedStep {
    /// One solid per body that reconstructed, in file order.
    pub solids: Vec<BrepSolid>,
    /// One per solid, in the same order (default when the file has none).
    pub appearances: Vec<BodyAppearance>,
    /// `(index into solids, approximation)` for every body the closure gate
    /// imported over its bar (`builder/closure.rs`): a typed statement that
    /// the body's volume is determined only to the bound the approximation
    /// carries. Empty on a file whose every body closes.
    pub approximations: Vec<(usize, crate::Approximation)>,
    /// A measured change to the edges read from this STEP file.
    pub edge_replacement_notice: Option<String>,
    /// What a successful partial import could not read, with the first body failure.
    pub missing_body_notice: Option<String>,
    /// Rejected mappings, including whether the bodies fell back to definition positions.
    pub placement_notice: Option<String>,
}

/// [`import_step`] plus the file's PRESENTATION colours: one
/// [`BodyAppearance`] per returned solid, in the same order.
///
/// This is the lane the IMPORT3D feature uses, because colour is stamped as
/// scene metadata on the names IT chooses — see
/// `feature_pipeline::features::import3d` and `io/appearance.rs` for the record
/// shape. A file with no presentation entities returns default (empty)
/// appearances, never a short vector, so callers can `zip` unconditionally.
pub fn import_step_with_appearance(
    text: &str,
) -> Result<(Vec<BrepSolid>, Vec<BodyAppearance>), String> {
    import_step_bodies(text)
        .map(|imported| (imported.solids, imported.appearances))
        .map_err(|error| error.to_string())
}

/// The approximations of one of a report's bodies, for a reader that imports by
/// way of translated STEP and gathers its bodies itself.
pub(crate) fn approximations_of(report: &StepImportReport, solid: usize) -> Vec<crate::Approximation> {
    report.approximations.iter().filter(|(index, _)| *index == solid).map(|(_, approximation)| approximation.clone()).collect()
}

/// Added to an approximation's code where its lengths and areas are those of
/// the body as defined, not of the copy a stretching placement makes of it.
pub const APPROXIMATION_AS_DEFINED: &str = ".as_defined";

/// A body's approximations where `placement` puts a copy of it. Under a move, a
/// turn, a mirror and one scale for all directions, the lengths, areas and
/// volumes they state follow the scale. Any other map changes a length or an
/// area by its direction, which they do not carry: they stay the definition's
/// and say so ([`APPROXIMATION_AS_DEFINED`]), without the distances by edge. Only the volume
/// bound is still the copy's, as every volume changes by the determinant.
pub(crate) fn placed_approximations(of: &[crate::Approximation], placement: &crate::AffineTransform) -> Vec<crate::Approximation> {
    let m = &placement.elements;
    let volume = placement.determinant3().abs();
    let scale = volume.cbrt();
    // Similar when the images of the axes are square to each other and of one length.
    let axes: [crate::Vec3; 3] = std::array::from_fn(|k| crate::Vec3::new(m[k], m[4 + k], m[8 + k]));
    let similar = (0..3).all(|i| (0..=i).all(|j| {
        (axes[i].dot(axes[j]) - if i == j { scale * scale } else { 0.0 }).abs() <= 1e-9 * scale * scale
    }));
    let mut placed = of.to_vec();
    if similar && (scale - 1.0).abs() <= 1e-9 {
        return placed;
    }
    for approximation in &mut placed {
        approximation.volume_bound = approximation.volume_bound.map(|bound| bound * volume);
        if similar {
            approximation.measured *= scale * scale;
            approximation.bar *= scale * scale;
            for edge in &mut approximation.edges {
                edge.off_carrier_mm *= scale;
            }
            approximation.message.push_str(&format!(" (as defined; this copy is placed at {scale} times that size)"));
        } else {
            approximation.code.push_str(APPROXIMATION_AS_DEFINED);
            approximation.edges.clear();
            approximation.message.push_str(&format!(
                " (all of the body as defined; this copy is stretched by its placement, which multiplies volumes by {volume})"
            ));
        }
    }
    placed
}

/// What [`import_step_report`] returns: the bodies, how gracefully the file
/// imported, and the import's diagnostics.
#[derive(Clone, Debug)]
pub struct StepImportReport {
    /// One solid per body that reconstructed, in file order.
    pub solids: Vec<BrepSolid>,
    /// The file's presentation colours, one per solid in the same order
    /// (default where the file styles nothing), as
    /// [`import_step_with_appearance`] returns them.
    pub appearances: Vec<BodyAppearance>,
    /// Things that did not come in (skipped, not fatal): a body that failed to
    /// reconstruct, an occurrence whose transform failed, or a mapping that was
    /// refused (`mapped::StepMappedItemError`).
    pub failed: usize,
    /// The first such failure's text, when `failed > 0`.
    pub first_error: Option<String>,
    /// The bodies the shell-closure gate refused, typed
    /// (`RefusalClass::UnsoundResult { defect: SoundnessDefect::VectorArea }`),
    /// in file order. Each is counted in `failed`. [`import_step`] and the
    /// feature lane refuse the whole file on any of these; this lane returns
    /// the bodies that did import beside them.
    pub refused: Vec<crate::KernelRefusal>,
    /// The bodies that FAILED to build with a typed cause that is not the
    /// closure gate's, in file order: the pinched-vertex split, a
    /// `BREP_WITH_VOIDS` certification, the post-build validation
    /// (2026-10-03). Each is counted in `failed`, and the first is
    /// `first_error`'s text; none refuses the whole file on any lane, which
    /// is the outcome their text had.
    pub failed_refusals: Vec<crate::KernelRefusal>,
    /// Open surface-model sheets skipped (not solids, so not in `failed`);
    /// also the counter `SHEETS_SKIPPED` in `diagnostics`.
    pub sheets_skipped: usize,
    /// `(index into solids, approximation)` for every imported body whose
    /// shell closes over its bar (`import.shell_closure`); see
    /// [`ImportedStep::approximations`].
    pub approximations: Vec<(usize, crate::Approximation)>,
    /// Every precision the file states, in millimetres, ascending — see
    /// `parse::stated_precisions_mm`. Empty when it states none.
    pub stated_precisions_mm: Vec<f64>,
    /// The import's diagnostics: measurements always, plus one
    /// `import.stated_precision_inconsistent` warning when the file's stated
    /// precision is far under the deviation its own geometry shows
    /// (`precision::stated_precision_diagnostics`). Informational only —
    /// acceptance never depends on it.
    pub diagnostics: crate::KernelDiagnostics,
}

/// The event code for a body that carries a derived trim off the fit bar (the
/// 1e-7 floor plus its stations' standoff) after the refit at the floor, which
/// the importer accepts as it did every fit before the bar, and the counters
/// and measure beside it. The residual
/// is the band `EntityTolerances` measures for that edge; the event names how
/// many are the file's residual and how many the fitter's miss, and the worst
/// with its numbers, so what the importer accepted before the bar silently is
/// visible (2026-09-26). Since 2026-10-03 both numbers are read BETWEEN the
/// fit's stations too (`geometry::trim_floor_reading`) and the class is the
/// corrected bar's: a trim within the floor of the file curve's standoff is
/// the file's residual whatever its image does along the carrier.
pub const TRIM_BOUNDED: &str = "import.trim_bounded";
pub const TRIMS_BOUNDED: &str = "import.trims_bounded";
pub const TRIMS_FITTER_MISS: &str = "import.trims_fitter_miss";
pub const TRIM_BOUND_MM: &str = "import.trim_bound_mm";
/// Bounded trims whose fit was CLAMPED into the carrier's chart, and the worst
/// 3D distance that clamp corresponds to (2026-09-30; a report, not a bar).
pub const TRIMS_CLAMPED: &str = "import.trims_clamped";
pub const TRIM_CLAMP_MM: &str = "import.trim_clamp_mm";

/// The shell-closure gate's readings on the bodies it ACCEPTED
/// (`builder/closure.rs`): the worst residual-to-bar ratio over the accepted
/// bodies, how many bodies the scan could not judge (span budget or an
/// unreadable face — accepted unjudged, one Degraded event each), and how
/// many bodies it refused (also in [`StepImportReport::refused`]).
pub const CLOSURE_RATIO_MAX: &str = "import.closure_ratio_max";
pub const CLOSURE_APPROXIMATE: &str = "import.closure_approximate";
pub const CLOSURE_UNJUDGED: &str = "import.closure_unjudged";
pub const CLOSURE_REFUSED: &str = "import.closure_refused";

/// Open `SHELL_BASED_SURFACE_MODEL` sheets the importer SKIPPED, counted
/// where it drops them (the flat lane, the occurrence lane once per part, and
/// [`import_step_assembly`] once per product body). A sheet is not a solid,
/// so it is neither `failed` nor `refused`; before 2026-10-12 it vanished
/// uncounted (table 3: ten in `BIMExample-Site.step`).
pub const SHEETS_SKIPPED: &str = "import.sheets_skipped";

/// A wall the file gives by its two rims alone, whose added seam could not be
/// proven clear of them, nor any other place for it (`builder/clear_seam.rs`).
pub const SEAM_MEETS_RIM: &str = "import.seam_meets_rim";

/// The same of a wall whose added seam could not be proven clear of a window
/// (`builder/seam_azimuth.rs`).
pub const SEAM_MEETS_WINDOW: &str = "import.seam_meets_window";

fn closure_diagnostics(
    notes: &[builder::ClosureNote],
    refused: &[crate::KernelRefusal],
    diagnostics: &mut crate::KernelDiagnostics,
) {
    for (index, note) in notes.iter().enumerate() {
        match note {
            builder::ClosureNote::Closed { residual, bar } => {
                diagnostics.measure_max(CLOSURE_RATIO_MAX, residual / bar);
            }
            builder::ClosureNote::Approximate(approximation) => {
                diagnostics.measure_max(CLOSURE_RATIO_MAX, approximation.measured / approximation.bar);
                diagnostics.count(CLOSURE_APPROXIMATE);
                diagnostics.event(
                    crate::DiagnosticSeverity::Degraded,
                    crate::KernelStage::Validate,
                    CLOSURE_APPROXIMATE,
                    format!("body {index}: {}", approximation.message),
                );
            }
            builder::ClosureNote::Unmeasured { reason, spans } => {
                diagnostics.count(CLOSURE_UNJUDGED);
                diagnostics.event(
                    crate::DiagnosticSeverity::Degraded,
                    crate::KernelStage::Validate,
                    CLOSURE_UNJUDGED,
                    format!("body {index}: shell closure not judged — {reason} ({spans} spans); the body is accepted unjudged, not certified closed."),
                );
            }
            builder::ClosureNote::Unreadable { first, count } => {
                diagnostics.count(CLOSURE_UNJUDGED);
                diagnostics.event(
                    crate::DiagnosticSeverity::Degraded,
                    crate::KernelStage::Validate,
                    CLOSURE_UNJUDGED,
                    format!("body {index}: shell closure not judged — {count} face(s) unreadable by the scan, first: {first}; the body is accepted unjudged, not certified closed."),
                );
            }
            builder::ClosureNote::AsAnEarlierCopy => {}
            builder::ClosureNote::Unjudged => {
                diagnostics.count(CLOSURE_UNJUDGED);
            }
            builder::ClosureNote::Overridden(refusal) => {
                diagnostics.count(CLOSURE_UNJUDGED);
                diagnostics.event(
                    crate::DiagnosticSeverity::Degraded,
                    crate::KernelStage::Validate,
                    CLOSURE_UNJUDGED,
                    format!("body {index}: held for capture; the closure guard would have refused: {}", refusal.message),
                );
            }
        }
    }
    diagnostics.count_n(CLOSURE_REFUSED, refused.len() as u64);
}

fn bounded_trim_diagnostics(
    bounded: &[Vec<builder::readings::BoundedTrim>],
    diagnostics: &mut crate::KernelDiagnostics,
) {
    for (index, trims) in bounded.iter().enumerate() {
        let Some(worst) = trims
            .iter()
            .max_by(|a, b| a.residual.partial_cmp(&b.residual).unwrap_or(std::cmp::Ordering::Equal))
        else {
            continue;
        };
        for trim in trims.iter().filter(|t| t.retained_source) {
            diagnostics.event(
                crate::DiagnosticSeverity::Degraded,
                crate::KernelStage::Collect,
                "import.retained_source_edge",
                format!(
                    "body {index} edge {} kept its source curve, {:.6e} mm off face #{}. The trim follows the projected feet within {:.6e} mm.",
                    trim.edge_id, trim.standoff, trim.face_ref, trim.image_to_foot
                ),
            );
        }
        let fitters = trims.iter().filter(|trim| trim.fitter).count();
        let clamped = trims.iter().filter(|trim| trim.clamped_excursion > 0.0).count();
        let worst_clamp = trims.iter().map(|trim| trim.clamped_distance).fold(0.0f64, f64::max);
        diagnostics.count_n(TRIMS_BOUNDED, trims.len() as u64);
        diagnostics.count_n(TRIMS_FITTER_MISS, fitters as u64);
        diagnostics.measure_max(TRIM_BOUND_MM, worst.residual);
        diagnostics.count_n(TRIMS_CLAMPED, clamped as u64);
        diagnostics.measure_max(TRIM_CLAMP_MM, worst_clamp);
        diagnostics.event(
            crate::DiagnosticSeverity::Degraded,
            crate::KernelStage::Collect,
            TRIM_BOUNDED,
            format!(
                "body {index}: {} trim(s) sit off the {:.0e} mm fit bar and carry their measured residual as their band ({} of them the file's residual, within the floor of the curve's standoff read between the stations; {} the fitter's miss); worst ADVANCED_FACE #{} (surface #{}) edge {}: {:.3e} mm, its curve {:.3e} mm off the carrier, the image {:.3e} mm off its feet ({}; {} at {} samples).{}",
                trims.len(),
                crate::PCURVE_REFINEMENT_TOLERANCE,
                trims.len() - fitters,
                fitters,
                worst.face_ref,
                worst.surface_ref,
                worst.edge_id,
                worst.residual,
                worst.standoff,
                worst.image_to_foot,
                if worst.fitter { "the fitter's miss" } else { "the file's residual" },
                worst.exit,
                worst.samples,
                if clamped > 0 {
                    format!(" {clamped} of them were clamped into their chart, by up to {worst_clamp:.3e} mm.")
                } else {
                    String::new()
                }
            ),
        );
    }
}

/// Like [`import_step`] but reports how many bodies failed and the first error,
/// so callers can distinguish a fully- from a partially-imported assembly —
/// and runs the stated-precision consistency check over the imported bodies,
/// whose result rides in [`StepImportReport::diagnostics`].
///
/// The check measures every edge and vertex of every body (the same
/// `EntityTolerances` reading the per-entity-tolerance census took), which is
/// why it lives on this lane and not on [`import_step_with_appearance`]: the
/// feature pipeline has no diagnostics channel to carry the answer, and a
/// measurement nobody reads is not worth its cost on every IMPORT3D.
pub fn import_step_report(text: &str) -> Result<StepImportReport, String> {
    import_step_report_with(text, false, true)
}

/// [`import_step_report`] building every OPEN_SHELL as a sheet body
/// (`BodyKind::Sheet`) among its solids, not skipping it: the Parasolid
/// lane's, whose translation writes a sheet body as an open shell.
pub(crate) fn import_step_report_with_sheets(text: &str) -> Result<StepImportReport, String> {
    import_step_report_with(text, true, true)
}

/// The faces of a STEP file sewn into one solid where their edges lie within
/// `tolerance` (mm) of each other: every body the file holds, an open shell or a
/// face set read as a sheet, joined and sewn by [`crate::solid_from_sheets`].
/// Refuses a file with nothing to sew, a body that did not reconstruct, and
/// sheets that leave an edge open (saying how many) or do not close a valid
/// solid. Faces that still leave an edge open after sewing at the caller's
/// tolerance do not bound a solid at that tolerance: a fault of the input, so
/// that refusal is classed invalid input here; [`crate::solid_from_sheets`]
/// keeps its own class for its other callers.
pub fn sew_step(text: &str, tolerance: f64) -> Result<crate::BrepSolid, crate::KernelRefusal> {
    use crate::{KernelRefusal, KernelStage};
    if !(tolerance.is_finite() && tolerance > 0.0) {
        return Err(KernelRefusal::input(KernelStage::Collect, "sew_step_tolerance", format!("sew_step: tolerance {tolerance} must be positive")));
    }
    let report = import_step_report_with_sheets(text).map_err(|e| KernelRefusal::input(KernelStage::Collect, "sew_step_read", format!("sew_step: {e}")))?;
    if report.failed > 0 {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "sew_step_body",
            format!("sew_step: {} bodies did not reconstruct: {}", report.failed, report.first_error.unwrap_or_default()),
        ));
    }
    if report.solids.is_empty() {
        return Err(KernelRefusal::input(KernelStage::Collect, "sew_step_empty", "sew_step: the file holds no faces".to_string()));
    }
    crate::solid_from_sheets(&report.solids, tolerance).map_err(|refusal| match &refusal.class {
        crate::RefusalClass::UnsupportedGeometry { what } if what == "sheets_open" => {
            KernelRefusal::input(refusal.stage, "sew_step_open", format!("sew_step: {}", refusal.message))
        }
        _ => refusal,
    })
}

/// [`import_step_report`] (with `sheets` as [`import_step_report_with_sheets`])
/// for a caller that drops the report's trim-reading diagnostics: the build
/// skips them.
pub(crate) fn import_step_report_dropping_readings(text: &str, sheets: bool) -> Result<StepImportReport, String> {
    import_step_report_with(text, sheets, false)
}

/// Every `EDGE_BASED_WIREFRAME_MODEL` of a Part 21 document, in file order,
/// as wire bodies (`BodyKind::Wire`, plan 3.3): the Parasolid lane's, whose
/// translation writes a wire body as one. Ordinary STEP import does not read
/// wireframes yet.
pub(crate) fn import_step_wires(text: &str) -> Result<Vec<BrepSolid>, String> {
    args::boundary(|| import_step_wires_inner(text))
}

fn import_step_wires_inner(text: &str) -> Result<Vec<BrepSolid>, String> {
    let entities = parse_data_section(text)?;
    let resolver = Resolver::new(&entities, derive_length_scale_mm(&entities));
    let mut models: Vec<usize> =
        entities.iter().filter(|(_, e)| e.has("EDGE_BASED_WIREFRAME_MODEL")).map(|(&id, _)| id).collect();
    models.sort_unstable();
    models.into_iter().map(|id| build_wire(&resolver, id)).collect()
}

fn import_step_report_with(text: &str, sheets: bool, readings: bool) -> Result<StepImportReport, String> {
    args::boundary(|| import_step_report_with_inner(text, sheets, readings))
}

fn import_step_report_with_inner(text: &str, sheets: bool, readings: bool) -> Result<StepImportReport, String> {
    let imported = bodies::collect_step_solids_with(text, sheets, readings)?;
    let mut diagnostics =
        precision::stated_precision_diagnostics(&imported.stated_precisions_mm, &imported.solids);
    bounded_trim_diagnostics(&imported.bounded_trims, &mut diagnostics);
    for (index, faces) in imported.crossed_seams.iter().enumerate() {
        for kept in faces {
            use builder::readings::SeamKept;
            let (code, face, why) = match kept {
                SeamKept::MeetsRim(face) => (SEAM_MEETS_RIM, face, "could not be proven clear of the wall's rims, there or at another place"),
                SeamKept::NotTurned(face) => (SEAM_MEETS_WINDOW, face, "could not be proven clear of the wall's windows, and the wall is no cylinder"),
                SeamKept::NoFreeLine(face) => (SEAM_MEETS_WINDOW, face, "could not be proven clear of the wall's windows, and windows and rims leave no other line free"),
                SeamKept::Unproven(face) => (SEAM_MEETS_WINDOW, face, "could not be proven clear of the wall's windows, and no other line could be proven either"),
            };
            diagnostics.event(
                crate::DiagnosticSeverity::Degraded,
                crate::KernelStage::Collect,
                code,
                format!("body {index} face #{face}: the seam added to this wall {why}; it stays where it is."),
            );
        }
    }
    if let Some(notice) = imported.edge_replacements.notice() {
        diagnostics.event(crate::DiagnosticSeverity::Info, crate::KernelStage::Collect,
            builder::edge_replacements::NOTICE_CODE, notice);
    }
    closure_diagnostics(&imported.closure_notes, &imported.refused_bodies, &mut diagnostics);
    diagnostics.count_n(SHEETS_SKIPPED, imported.sheets_skipped as u64);
    if let Some(band) = imported.unstated_identity_band_mm {
        diagnostics.measure_max(precision::UNSTATED_IDENTITY_BAND_MM, band);
    }
    Ok(StepImportReport {
        solids: imported.solids,
        appearances: imported.appearances,
        failed: imported.failed,
        first_error: imported.first_error,
        refused: imported.refused_bodies,
        failed_refusals: imported.failed_refusals,
        sheets_skipped: imported.sheets_skipped,
        approximations: imported
            .closure_notes
            .iter()
            .enumerate()
            .filter_map(|(index, note)| note.approximation().map(|a| (index, a.clone())))
            .collect(),
        stated_precisions_mm: imported.stated_precisions_mm,
        diagnostics,
    })
}
