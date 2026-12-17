//! Authored physical layers of a rigid PCB, from front to back.

use serde::{Deserialize, Serialize};

/// The document family version for boards that store a physical stack.
/// A legacy reader refuses it rather than applying its implicit thickness.
pub const DOCUMENT_VERSION: u32 = 7;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum DielectricKind {
    Core,
    Prepreg,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Dielectric {
    pub kind: DielectricKind,
    pub thickness_nm: u64,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub material: Option<String>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub epsilon_r: Option<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub loss_tangent: Option<f64>,
}

#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Layers {
    /// Copper foil thicknesses in board layer order.
    pub copper_nm: Vec<u64>,
    /// One dielectric in each gap between successive foils, in the same order.
    pub dielectric: Vec<Dielectric>,
    /// The thickness of the mask on the front and then the back.
    pub mask_nm: [u64; 2],
}

/// The checked stack, keeping the authored dimensions at nanometre precision.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(try_from = "Layers", into = "Layers")]
pub struct Stackup(Layers);

impl TryFrom<Layers> for Stackup {
    type Error = String;

    fn try_from(layers: Layers) -> Result<Self, Self::Error> {
        let copper = layers.copper_nm.len();
        if !(2..=32).contains(&copper) || !copper.is_multiple_of(2) {
            return Err(
                "A rigid physical stack requires an even number of copper layers from 2 to 32"
                    .into(),
            );
        }
        if layers.dielectric.len() != copper - 1 {
            return Err(
                "The physical stack needs a dielectric in each gap between copper foils".into(),
            );
        }
        let thicknesses = layers
            .copper_nm
            .iter()
            .copied()
            .chain(layers.dielectric.iter().map(|layer| layer.thickness_nm))
            .chain(layers.mask_nm);
        let mut total = 0u128;
        for thickness in thicknesses {
            if thickness == 0 {
                return Err("Layer thickness in a physical stack must be positive".into());
            }
            total += u128::from(thickness);
        }
        // The board drawing limit is 100 m in the plane and through the stack.
        if total > 100_000_000_000 {
            return Err("The physical stack exceeds the board drawing area".into());
        }
        for (index, layer) in layers.dielectric.iter().enumerate() {
            if layer
                .material
                .as_ref()
                .is_some_and(|name| name.trim().is_empty())
                || layer
                    .epsilon_r
                    .is_some_and(|value| !value.is_finite() || value <= 0.)
                || layer
                    .loss_tangent
                    .is_some_and(|value| !value.is_finite() || value < 0.)
            {
                return Err(format!(
                    "Dielectric {} has invalid material properties",
                    index + 1
                ));
            }
        }
        Ok(Self(layers))
    }
}

impl From<Stackup> for Layers {
    fn from(stackup: Stackup) -> Self {
        stackup.0
    }
}

impl Stackup {
    pub fn layer_count(&self) -> u8 {
        self.0.copper_nm.len() as u8
    }

    pub fn layers(&self) -> &Layers {
        &self.0
    }

    /// Between the inside surfaces of the two outer foils. The inner foils
    /// are embedded in this span and add to the thickness of the dielectric.
    pub fn laminate_nm(&self) -> u64 {
        let copper = &self.0.copper_nm;
        copper[1..copper.len() - 1].iter().sum::<u64>()
            + self
                .0
                .dielectric
                .iter()
                .map(|layer| layer.thickness_nm)
                .sum::<u64>()
    }

    pub fn finished_nm(&self) -> u64 {
        let copper = &self.0.copper_nm;
        self.laminate_nm()
            + copper[0]
            + copper[copper.len() - 1]
            + self.0.mask_nm.iter().sum::<u64>()
    }

    /// Ordered Z bounds of one copper foil. Z=0 is the top copper reference,
    /// with the first foil outside the laminate and positive Z facing up.
    pub fn copper_span_nm(&self, layer: u8) -> Option<(i64, i64)> {
        let layer = usize::from(layer);
        let thickness = *self.0.copper_nm.get(layer)? as i64;
        if layer == 0 {
            return Some((0, thickness));
        }
        let core = self.0.dielectric[..layer]
            .iter()
            .map(|item| item.thickness_nm)
            .sum::<u64>();
        let foils = self.0.copper_nm[1..layer].iter().sum::<u64>();
        let top = -((core + foils) as i64);
        Some((top - thickness, top))
    }

    /// The existing seating convention puts the reference on the inside
    /// face of its outer foil. Inner layers refer to their foil midplane.
    pub(crate) fn copper_plane_nm(&self, layer: u8) -> Option<f64> {
        let (low, high) = self.copper_span_nm(layer)?;
        Some(if layer == 0 {
            low as f64
        } else if layer + 1 == self.layer_count() {
            high as f64
        } else {
            (low + high) as f64 / 2.
        })
    }
}

