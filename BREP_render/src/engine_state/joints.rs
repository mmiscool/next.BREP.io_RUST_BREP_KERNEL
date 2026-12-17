//! Review candidate seams before making one fitted weld per accepted edge.
//! Display extents are a shortlist only. Only the kernel can establish fit.
use super::EngineState;
use serde_json::{Value,json};
use std::collections::{BTreeMap,BTreeSet};

impl EngineState {
    fn seam_owners(&self) -> BTreeMap<String,String> {
        let mut used=BTreeMap::new();
        for feature in self.history.features() {
            if !brep_kernel::is_weld_type(feature["type"].as_str().unwrap_or("")) { continue; }
            let p=&feature["inputParams"];
            let refs=&p["seam"];
            for name in refs.as_array().into_iter().flatten().chain(std::iter::once(refs)).filter_map(Value::as_str) {
                used.insert(name.to_owned(),p["id"].as_str().unwrap_or_default().to_owned());
            }
        }
        used
    }

    /// Selected edges are explicit. With two or more bodies, offer an edge
    /// only if its full sampled span lies inside another selected body's box.
    pub fn joint_candidates(&self,edges:&[String],members:&[String]) -> Result<Value,String> {
        if self.run_pending() { return Err("Wait for the rebuild".into()); }
        let used=self.seam_owners();
        let solids=members.iter().map(|id|self.scene.solid(id).ok_or_else(||format!("Missing member {id}")))
            .collect::<Result<Vec<_>,_>>()?;
        let mut missing=edges.iter().map(String::as_str).collect::<BTreeSet<_>>();
        let mut rows=BTreeMap::new();
        for owner in self.scene.solids() {
            if owner.is_sketch { continue; }
            let include=members.contains(&owner.name);
            for edge in &owner.edges {
                if edge.aux || edge.name.is_empty() || edge.polyline.len()<2 { continue; }
                let selected=missing.remove(edge.name.as_str());
                if !selected && !include { continue; }
                let mut adjacent=Vec::new();
                for other in &solids {
                    if other.name==owner.name { continue; }
                    let inside=edge.polyline.iter().all(|p|(0..3).all(|axis|{
                        let value=f64::from(p[axis]);
                        let margin=1e-5+value.abs()*1e-6;
                        value>=other.bbox.min[axis]-margin && value<=other.bbox.max[axis]+margin
                    }));
                    if inside { adjacent.push(&other.name); }
                }
                if !selected && adjacent.is_empty() { continue; }
                rows.insert(edge.name.clone(),json!({"edge":edge.name,"member":owner.name,"supports":adjacent,
                    "coveredBy":used.get(&edge.name),"ambiguous":adjacent.len()>1}));
            }
        }
        if let Some(name)=missing.first() { return Err(format!("Missing edge {name}")); }
        Ok(json!({"candidates":rows.into_values().collect::<Vec<_>>()}))
    }

    /// Check the complete staged suffix together. Testing each joint against
    /// the original alone misses interference between new deposits.
    pub fn fit_selected_seams(&mut self,edges:&[String],leg:f64,second:Option<f64>) -> Result<Value,String> {
        if let Some(reason)=self.history.locked() { return Err(reason.into()); }
        if edges.is_empty() { return Err("Choose at least one uncovered seam".into()); }
        if !(leg.is_finite() && leg>0.) || second.is_some_and(|n|!n.is_finite() || n<0.) {
            return Err("Use a positive leg and a nonnegative second leg".into());
        }
        let review=self.joint_candidates(edges,&[])?;
        for row in review["candidates"].as_array().into_iter().flatten() {
            if let Some(id)=row["coveredBy"].as_str() { return Err(format!("Seam already referenced by {id}")); }
        }
        let mut staged=self.history.clone();
        let mut request:brep_kernel::HistoryRequest=serde_json::from_value(self.run_request_value()).map_err(|e|e.to_string())?;
        if self.history.rollback()!=self.history.len().saturating_sub(1) {
            return Err("Roll to the end before adding a batch".into());
        }
        // The live prefix stops after the old tail even with a fully
        // unrolled document. Include the proposed suffix in this trial.
        request.stop_at_id=None;
        let mut ids=Vec::new();
        let mut features=Vec::new();
        let mut seen=BTreeSet::new();
        for edge in edges {
            if !seen.insert(edge) { return Err(format!("Repeated seam {edge}")); }
            let id=staged.next_feature_id("WELD");
            let feature=json!({"type":"WELD","inputParams":{"id":id,"seam":[edge],"legSize":leg,"legSize2":second.unwrap_or(0.),
                "placement":"FITTED","generateSolid":true}});
            request.features.push(serde_json::from_value(feature.clone()).map_err(|e|e.to_string())?);
            features.push(feature);
            ids.push(id);
        }
        let outcome=self.execute_plugin_history(&request);
        for (edge,id) in edges.iter().zip(&ids) {
            let Some(result)=outcome.results.iter().find(|r|r.id==*id) else { return Err(format!("Could not evaluate {edge}")); };
            if let Some(reason)=&result.error { return Err(format!("{edge} — {reason}")); }
            if result.fillet_runs.is_empty() || result.added.is_empty() { return Err(format!("No fitted deposit for {edge}")); }
        }
        if let Some(e)=outcome.results.iter().find_map(|r|r.error.as_ref()) { return Err(e.clone()); }
        self.history.retain_feature_allocations(&staged);
        let report=self.add_features(&features);
        if let Some(e)=serde_json::from_str::<Value>(&report).ok().and_then(|v|v["error"].as_str().map(str::to_owned)) { return Err(e); }
        Ok(json!({"ids":ids}))
    }

    pub fn callout_review(&mut self,view:&str,add:&[String]) -> Result<Value,String> {
        if self.run_pending() { return Err("Wait for the rebuild".into()); }
        let mut state=self.pmi_state();
        let saved=state.find_view(view).ok_or("Choose a saved PMI view")?;
        let mut counts=BTreeMap::<String,usize>::new();
        let mut missing=Vec::new();
        let mut duplicate=Vec::new();
        let mut stale=Vec::new();
        let mut text=Vec::new();
        let mut disabled=Vec::new();
        for f in self.history.features() {
            if brep_kernel::is_weld_type(f["type"].as_str().unwrap_or("")) {
                if let Some(id)=f["inputParams"]["id"].as_str() { counts.insert(id.into(),0); }
            }
        }
        for a in saved.annotations.iter().filter(|a|a.kind=="weldCallout") {
            let id=a.id().to_string();
            let target=a.params["weld"].as_str().unwrap_or("");
            if !a.enabled { disabled.push(id); continue; }
            if target.is_empty() { text.push(id); continue; }
            let Some(count)=counts.get_mut(target) else { stale.push(id); continue };
            *count+=1;
            if self.pmi_report.as_ref().and_then(|report|report.annotation(a.id())).is_some_and(|r|r.status==brep_kernel::PmiStatus::Error) {
                stale.push(id);
            }
        }
        for (id,count) in &counts {
            if *count==0 { missing.push(id.clone()); }
            if *count>1 { duplicate.push(id.clone()); }
        }
        let mut added=Vec::new();
        if !add.is_empty() {
            if let Some(reason)=self.history.locked() { return Err(reason.into()); }
            let def=brep_kernel::pmi_type("weldCallout").ok_or("Weld callout unavailable")?;
            for weld in add {
                let Some(i)=missing.iter().position(|id|id==weld) else { return Err(format!("Expected a missing weld callout for {weld}")); };
                missing.remove(i);
                let id=state.next_id(def.short_name);
                let mut params=json!({"id":id,"weld":weld});
                crate::pmi_weld_symbol::seed_defaults("weldCallout",params.as_object_mut().unwrap());
                state.find_view_mut(view).unwrap().annotations.push(brep_kernel::PmiAnnotation {
                    kind:"weldCallout".into(),params,enabled:true,persistent_data:Value::Null,plugin_replay:None,label_world:None,
                });
                added.push(id);
            }
            self.write_pmi_state(state);
        }
        Ok(json!({"missing":missing,"duplicate":duplicate,"stale":stale,"textOnly":text,"disabled":disabled,"added":added}))
    }
}
