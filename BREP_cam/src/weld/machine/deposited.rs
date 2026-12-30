//! Coverage of the bead solids left by passes in a saved job.
use crate::model::Point3;
use serde::{Deserialize, Serialize};

#[cfg(feature = "kernel")]
pub(super) const EXCLUSION: &str = "Deposits use the modelled bead envelope and the solved progression along the pass. The wire and arc intentionally meet the joint. Clearance uses each declared machine solid as supplied, with no separate wire or arc geometry.";

#[cfg(feature = "kernel")]
pub use super::own_deposit::DepositMotion;

#[cfg(feature = "kernel")]
pub(super) const OWN_BEAD_UNKNOWN: &str = "this pass returns over its own deposit, whose shape is unavailable. Model the bead at its deposited width and height, or revise and recheck the closing torch path.";

#[cfg(feature = "kernel")]
pub struct DepositedBead<'a> {
    pub weld: &'a str,
    pub pass: &'a str,
    pub name: Option<&'a str>,
    pub solid: Result<&'a brep_kernel::BrepSolid, &'a str>,
    /// Fixed motion event indices, or rotating pass boundaries (zero before the first pass).
    pub active: std::ops::Range<usize>,
    /// Motion of this separate, modelled deposit while the process is on.
    pub motion: Option<&'a DepositMotion>,
    /// A return to the pass's start when separate deposition geometry is unavailable.
    pub revisits_at: Option<usize>,
}

#[cfg_attr(feature = "schema", derive(schemars::JsonSchema))]
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(rename_all = "camelCase")]
pub struct DepositedBeadReport {
    pub weld: String,
    pub pass: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub name: Option<String>,
    /// Dimensions of the enclosing control hull along the model's XYZ axes.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub model_envelope_mm: Option<Point3>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub reason: Option<String>,
}

#[cfg(feature = "kernel")]
impl DepositedBead<'_> {
    pub(super) fn coverage(&self, prepared: Result<Point3, String>) -> DepositedBeadReport {
        let (model_envelope_mm, reason) = match prepared {
            Ok(size) => (Some(size), None),
            Err(reason) => (None, Some(reason)),
        };
        DepositedBeadReport {
            weld: self.weld.into(),
            pass: self.pass.into(),
            name: self.name.map(str::to_owned),
            model_envelope_mm,
            reason,
        }
    }
}

#[cfg(feature = "kernel")]
pub(super) fn validate_solid(solid: &brep_kernel::BrepSolid) -> Result<(), String> {
    if !solid.kind.is_solid()
        || solid.shells.is_empty()
        || solid.shells.iter().any(|shell| shell.faces.is_empty())
    {
        return Err("clearance requires a closed solid".into());
    }
    if let Some(issue) = solid.validate().into_iter().find(|issue| issue.severity == "error") {
        return Err(format!("unusable clearance solid: {}", issue.message));
    }
    Ok(())
}
