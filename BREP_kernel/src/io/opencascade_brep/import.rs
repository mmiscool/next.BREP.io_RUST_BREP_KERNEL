//! OpenCASCADE BRep text to kernel solids, by way of the STEP importer. A
//! body that cannot be read correctly is refused by name; a file never
//! imports short.

use super::reader::{read, Model};
use super::to_step::{Bodies, BodyKind};
use crate::topology::BrepSolid;

/// What [`import_opencascade_brep_report`] returns.
#[derive(Clone, Debug)]
pub struct OpencascadeBrepImportReport {
    /// The bodies, in file order. The format has no names or colours.
    pub solids: Vec<BrepSolid>,
    /// The version of the format the file is in (1 to 3).
    pub version: u8,
    /// Curves the kernel has no exact form for, fitted to within 1e-7 mm:
    /// offsets of curves other than lines and circles, and edges the file
    /// gives only on a curved surface, not along its parameters.
    pub fitted_curves: usize,
    /// `(index into solids, approximation)`, as [`crate::StepImportReport::approximations`].
    pub approximations: Vec<(usize, crate::Approximation)>,
}

/// One body built: its solids, their approximations and what was fitted.
struct Built {
    kind: BodyKind,
    solids: Vec<BrepSolid>,
    approximations: Vec<(usize, crate::Approximation)>,
    fitted_curves: usize,
}

/// Read OpenCASCADE BRep text (`.brep`, `.brp`), its lengths taken as
/// millimetres (the format states no unit), into bodies.
pub fn import_opencascade_brep(text: &str) -> Result<Vec<BrepSolid>, String> {
    Ok(import_opencascade_brep_report(text)?.solids)
}

/// [`import_opencascade_brep`] with the file's version and what was fitted.
pub fn import_opencascade_brep_report(text: &str) -> Result<OpencascadeBrepImportReport, String> {
    let failed = |e: String| format!("opencascade_brep_import: {e}");
    if super::is_opencascade_brep_binary(text.as_bytes()) {
        return Err(failed("the file is the binary form of the format, which is not read; save it as text".into()));
    }
    let model = read(text).map_err(failed)?;
    import_model(&model).map_err(failed)
}

fn import_model(model: &Model) -> Result<OpencascadeBrepImportReport, String> {
    let mut bodies = Bodies::collect(model)?;
    let mut report = OpencascadeBrepImportReport { solids: Vec::new(), version: model.version, fitted_curves: 0, approximations: Vec::new() };
    let count = bodies.len();
    for index in 0..count {
        let named = |e: String| if count == 1 { e } else { format!("body {}: {e}", index + 1) };
        let built = import_body(&mut bodies, index).map_err(named)?;
        let before = report.solids.len();
        report.approximations.extend(built.approximations.into_iter().map(|(solid, approximation)| (before + solid, approximation)));
        report.solids.extend(built.solids);
        report.fitted_curves += built.fitted_curves;
    }
    Ok(report)
}

fn import_body(bodies: &mut Bodies, index: usize) -> Result<Built, String> {
    let first = build(bodies, index, false);
    // A mirrored placement, or a solid written inside out, has its faces
    // towards the material: the body is the same one turned over.
    let inside_out = match &first {
        Ok(Built { kind: BodyKind::Solid, solids, .. }) => solids.iter().any(|s| crate::solid_signed_volume(s).is_ok_and(|v| v < 0.0)),
        Ok(_) => false,
        Err(_) => true,
    };
    if inside_out {
        if let Ok(turned @ Built { kind: BodyKind::Solid, .. }) = build(bodies, index, true) {
            if turned.solids.iter().all(|s| crate::solid_signed_volume(s).is_ok_and(|v| v > 0.0)) {
                return Ok(turned);
            }
        }
        if first.is_ok() {
            return Err("the solid is inside out and does not close when turned over".into());
        }
    }
    first
}

fn build(bodies: &mut Bodies, index: usize, inverted: bool) -> Result<Built, String> {
    let body = bodies.step(index, inverted)?;
    if body.kind == BodyKind::Wire {
        let wires = crate::step_import::import_step_wires(&body.step)?;
        return if wires.is_empty() { Err("the wire produced no body".into()) } else { Ok(Built { kind: body.kind, solids: wires, approximations: Vec::new(), fitted_curves: body.fitted_curves }) };
    }
    let step = crate::step_import::import_step_report_dropping_readings(&body.step, body.kind == BodyKind::Sheet)?;
    if step.failed > 0 {
        return Err(step.first_error.unwrap_or_else(|| "the body did not import".into()));
    }
    if step.sheets_skipped > 0 {
        return Err("a shell of the solid is open and does not bound it".into());
    }
    if step.solids.is_empty() {
        return Err("the body produced no solid".into());
    }
    Ok(Built { kind: body.kind, solids: step.solids, approximations: step.approximations, fitted_curves: body.fitted_curves })
}
