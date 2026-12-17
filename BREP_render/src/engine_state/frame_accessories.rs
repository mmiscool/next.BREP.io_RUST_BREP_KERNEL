//! Part-local accessory placements composed from ordinary history features.
use super::EngineState;
use serde_json::{json,Value};

impl EngineState {
    // An accepted through cut owns the named cylindrical wall. A suppressed,
    // rolled-back or failed Hole leaves only the undrilled blank. Stock mass
    // always uses the original blank, as for other machined members.
    pub(super) fn identify_drilled_feet(&mut self) {
        for cut in &mut self.member_cuts {
            if !cut.section.starts_with("FOOT ") { continue; }
            let Some(id)=self.entity_origin.get(&format!("{}:Mount:P1_Hole_S",cut.id)) else { continue };
            let Some(h)=self.history.features().iter().find(|f|f["type"]=="H" && f["inputParams"]["id"]==id.as_str()) else { continue };
            let diameter=&h["inputParams"]["diameter"];
            if let Some(d)=diameter.as_f64().or_else(|| {
                let source=diameter.as_str()?;
                brep_kernel::Env::build(&self.history.expressions(), &self.history.configurator()).ok()?.eval(source).ok()
            }) {
                cut.section.push_str(&format!(" 4 x Ø{d}"));
            }
        }
    }

    pub fn place_mounting_foot(&mut self,key:&str,template:&Value,seat:&str,edge:&str) -> Result<Value,String> {
        if self.history_has_assembly() { return Err("Open the member part to place a mounting foot".into()); }
        if let Some(reason)=self.history.locked().or_else(||self.history.busy()) { return Err(reason.into()); }
        if self.run_pending() || self.expression_preview().is_some() || self.history.rollback()!=self.history.len().saturating_sub(1) {
            return Err("Finish rebuilding and roll to the end before mounting a foot".into());
        }
        let mut staged=self.history.clone();
        let plate=staged.next_feature_id("FPL");
        let drill=staged.next_feature_id("H");
        let features=[
            json!({"type":"FRAME.PLATE","inputParams":{"id":plate,"kind":"FOOT","faces":[seat],"direction":edge,
                "template":key,"width":template["width"],"height":template["height"],"thickness":template["thickness"],
                "pitchX":template["pitchX"],"pitchY":template["pitchY"],"clearance":template["clearance"]}}),
            json!({"type":"H","inputParams":{"id":drill,"face":format!("{plate}:Mount"),
                "diameter":template["diameter"],"holeType":"SIMPLE","throughAll":true,
                "boolean":{"operation":"SUBTRACT","targets":[plate]}}})
        ];
        let request = self.accessory_request(&features)?;
        let (plate_name, drill_id) = (plate.clone(), drill.clone());
        let net = trial(request, "Mounting foot", move |history| {
            let drilled = history.results.iter().find(|r| r.id == drill_id && r.feature_type == "H")
                .and_then(|r| r.added.iter().find(|body| body.name == plate_name))
                .ok_or("Foot was not drilled")?;
            Ok(brep_kernel::mass_properties_handle_native(drilled.handle, 1.)?.volume.abs())
        })?;
        self.history.retain_feature_allocations(&staged);
        let report=self.add_features(&features);
        if let Some(e)=serde_json::from_str::<Value>(&report).ok().and_then(|v|v["error"].as_str().map(str::to_owned)) { return Err(e); }
        Ok(json!({"plate":plate,"hole":drill,"template":key,"size":template["size"],
            "diameter":template["diameter"],"netVolumeMm3":net}))
    }

    /// Check both ordinary gussets against active stock before adding one undo step.
    pub fn place_gusset_pair(
        &mut self,
        template: &str,
        seats: &[String; 2],
        thickness: f64,
        legs: [f64; 2],
        spacing: f64,
        midpoint: f64,
    ) -> Result<Value, String> {
        if self.history_has_assembly() {
            return Err("Open the member part to place a gusset pair".into());
        }
        if let Some(reason) = self.history.locked().or_else(|| self.history.busy()) {
            return Err(reason.into());
        }
        if self.run_pending() || self.expression_preview().is_some()
            || self.history.rollback() != self.history.len().saturating_sub(1)
        {
            return Err("Finish rebuilding and roll to the end before placing a gusset pair".into());
        }
        if seats[0] == seats[1] || seats.iter().any(|seat| seat.trim().is_empty()) {
            return Err("Select two distinct gusset seats in leg order".into());
        }
        if [thickness, legs[0], legs[1], spacing].iter()
            .any(|value| !value.is_finite() || *value <= 0.)
        {
            return Err("Use positive gusset dimensions in mm".into());
        }
        let offsets = [midpoint - spacing * 0.5, midpoint + spacing * 0.5];
        if !offsets.iter().all(|offset| offset.is_finite())
            || spacing <= thickness || offsets[1] - offsets[0] <= thickness
        {
            return Err("Use finite offsets and a centre spacing greater than plate thickness".into());
        }
        let mut staged = self.history.clone();
        let mut next_plate = || loop {
            let id = staged.next_feature_id("FPL");
            if self.history.index_of(&id).is_none() {
                break id;
            }
        };
        let plates = [next_plate(), next_plate()];
        let features = std::array::from_fn::<_, 2, _>(|i| {
            json!({"type":"FRAME.PLATE","inputParams":{
                "id":plates[i],"kind":"GUSSET","faces":seats,"thickness":thickness,
                "leg1":legs[0],"leg2":legs[1],"offset":offsets[i],"template":template
            }})
        });
        let request = self.accessory_request(&features)?;
        let expected = plates.clone();
        trial(request, "Gusset pair", move |history| {
            for id in expected {
                let accepted = history.results.iter().find(|r| r.id == id)
                    .is_some_and(|r| r.member_cut.is_some() && r.added.iter().any(|b| b.name == id));
                if !accepted {
                    return Err(format!("Gusset plate {id} was not built in the active view"));
                }
            }
            Ok(())
        })?;
        let report = self.add_features(&features);
        if let Some(error) = serde_json::from_str::<Value>(&report).ok()
            .and_then(|report| report["error"].as_str().map(str::to_owned))
        {
            return Err(error);
        }
        self.history.retain_feature_allocations(&staged);
        Ok(json!({"template":template,"plates":plates,"offsetsMm":offsets}))
    }

    fn accessory_request(&self, features: &[Value]) -> Result<brep_kernel::HistoryRequest, String> {
        let mut request: brep_kernel::HistoryRequest =
            serde_json::from_value(self.run_request_value()).map_err(|error| error.to_string())?;
        request.stop_at_id = None;
        for feature in features {
            request.features.push(serde_json::from_value(feature.clone()).map_err(|error| error.to_string())?);
        }
        Ok(request)
    }
}

#[cfg(target_arch = "wasm32")]
fn trial<T>(
    _: brep_kernel::HistoryRequest,
    label: &str,
    _: impl FnOnce(&brep_kernel::HistoryResult) -> Result<T, String>,
) -> Result<T, String> {
    Err(format!("{label} preflight requires the native application"))
}

#[cfg(not(target_arch = "wasm32"))]
fn trial<T: Send + 'static>(
    request: brep_kernel::HistoryRequest,
    label: &str,
    inspect: impl FnOnce(&brep_kernel::HistoryResult) -> Result<T, String> + Send + 'static,
) -> Result<T, String> {
    let parts = brep_kernel::parts_library_map();
    std::thread::Builder::new().stack_size(32 * 1024 * 1024).spawn(move || {
        brep_kernel::install_parts_library(&parts);
        let history = brep_kernel::execute_history(&request);
        for result in &history.results {
            if let Some(error) = &result.error {
                return Err(format!("{}: {error}", result.id));
            }
            if !result.unresolved.is_empty() {
                return Err(format!("Unresolved references on {}", result.id));
            }
        }
        inspect(&history)
    }).map_err(|error| error.to_string())?.join()
        .map_err(|_| format!("{label} preflight failed"))?
}
