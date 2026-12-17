//! Authored world-space inspection positions, independent of weld features.
use super::EngineState;
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

pub const SPOT_POINT_SETS_KEY: &str = "spotPointSets";

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields, rename_all = "camelCase")]
pub struct SpotPointSet {
    pub format: String,
    pub version: u32,
    pub units: String,
    pub coordinate_space: String,
    pub id: String,
    pub points: Vec<SpotReviewPoint>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SpotReviewPoint {
    pub id: String,
    pub point: [f64; 3],
    pub inward: [f64; 3],
    pub attachment: Option<SpotStockAttachment>,
}

#[derive(Clone, Debug, Deserialize, PartialEq, Serialize)]
#[serde(deny_unknown_fields)]
pub struct SpotStockAttachment {
    pub body: String,
    pub face: String,
}

impl SpotPointSet {
    pub fn empty(id: String) -> Self {
        Self {
            format: "brep-spot-points".into(),
            version: 1,
            units: "mm".into(),
            coordinate_space: "DOCUMENT_WORLD".into(),
            id,
            points: Vec::new(),
        }
    }

    fn validate(&self) -> Result<(), String> {
        if self.format != "brep-spot-points"
            || self.version != 1
            || self.units != "mm"
            || self.coordinate_space != "DOCUMENT_WORLD"
        {
            return Err(
                "Use brep-spot-points version 1 in mm and DOCUMENT_WORLD coordinates".into(),
            );
        }
        if !valid_name(&self.id) {
            return Err("Enter a point set ID".into());
        }
        let mut ids = BTreeSet::new();
        for row in &self.points {
            if !valid_name(&row.id) {
                return Err("Every spot review point needs an ID".into());
            }
            if !ids.insert(&row.id) {
                return Err(format!("Duplicate spot review point ID {}", row.id));
            }
            if !row.point.iter().all(|n| n.is_finite()) || row.unit_inward().is_none() {
                return Err(format!(
                    "Point {} needs a finite position and nonzero finite inward normal",
                    row.id
                ));
            }
            if let Some(anchor) = &row.attachment {
                if !valid_name(&anchor.body) || !valid_name(&anchor.face) {
                    return Err(format!("Point {} needs both a stock body and face", row.id));
                }
            }
        }
        Ok(())
    }
}

impl SpotReviewPoint {
    pub(super) fn unit_inward(&self) -> Option<[f64; 3]> {
        if !self.inward.iter().all(|n| n.is_finite()) {
            return None;
        }
        let scale = self.inward.into_iter().map(f64::abs).fold(0.0, f64::max);
        if scale == 0.0 {
            return None;
        }
        let [x, y, z] = self.inward.map(|n| n / scale);
        let length = x.hypot(y).hypot(z);
        Some([x / length, y / length, z / length])
    }
}

fn valid_name(name: &str) -> bool {
    !name.is_empty() && name.trim() == name && !name.chars().any(char::is_control)
}

impl EngineState {
    pub fn spot_point_sets(&self) -> Result<BTreeMap<String, SpotPointSet>, String> {
        let Some(block) = self.history.document_block(SPOT_POINT_SETS_KEY) else {
            return Ok(BTreeMap::new());
        };
        let sets: BTreeMap<String, SpotPointSet> = serde_json::from_value(block.clone())
            .map_err(|error| format!("Invalid spot point sets: {error}"))?;
        for (id, set) in &sets {
            if id != &set.id {
                return Err(format!(
                    "Spot point set key {id} differs from its packet ID"
                ));
            }
            set.validate()?;
        }
        Ok(sets)
    }

    pub fn save_spot_point_set(&mut self, set: SpotPointSet) -> Result<SpotPointSet, String> {
        if let Some(reason) = self.history.locked().or_else(|| self.history.busy()) {
            return Err(reason.into());
        }
        set.validate()?;
        let mut sets = self.spot_point_sets()?;
        if sets.get(&set.id) != Some(&set) {
            sets.insert(set.id.clone(), set.clone());
            let block = serde_json::to_value(sets).map_err(|error| error.to_string())?;
            self.history
                .set_document_block(SPOT_POINT_SETS_KEY, Some(block), None);
            self.dirty = true;
        }
        Ok(set)
    }
}
