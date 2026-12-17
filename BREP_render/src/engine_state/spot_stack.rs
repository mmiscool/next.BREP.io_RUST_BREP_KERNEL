//! On-demand planar stock review for solved laps and imported positions.
use super::EngineState;
use serde_json::{json, Value};

impl EngineState {
    #[cfg(target_arch = "wasm32")]
    pub fn spot_stack(&self, _: &str) -> Result<Value, String> {
        Err("Spot stack review requires the native application".into())
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub fn spot_stack(&self, id: &str) -> Result<Value, String> {
        let mut request: brep_kernel::HistoryRequest = serde_json::from_value(self.run_request_value())
            .map_err(|e|format!("Cannot read spot history: {e}"))?;
        let index = |name: &str| request.features.iter()
            .position(|f| f.input_params["id"].as_str() == Some(name));
        let selected = index(id).ok_or_else(||format!("Missing spot weld {id}"))?;
        if request.features[selected].feature_type != "WELD.SPOT" {
            return Err(format!("{id} is not a spot weld"));
        }
        if request.stop_at_id.as_deref().and_then(index).is_some_and(|i| i < selected)
            || request.stop_before_id.as_deref().and_then(index).is_some_and(|i| i <= selected) {
            return Err(format!("{id} lies beyond the active history"));
        }
        request.stop_at_id = Some(id.to_owned());
        let tools = self.tool_bodies();
        let parts = brep_kernel::parts_library_map();
        let mut spots = std::thread::Builder::new().stack_size(32*1024*1024).spawn(move || {
            brep_kernel::install_parts_library(&parts);
            native::review(request, selected, tools)
        }).map_err(|e| e.to_string())?.join().map_err(|_| "Spot stack replay failed".to_owned())??;
        self.describe_stack_stock(&mut spots);
        Ok(json!({"weld":id,"spots":spots}))
    }

    #[cfg(target_arch = "wasm32")]
    pub fn review_spot_point_set(&self, _: &str) -> Result<Value, String> {
        Err("Spot point set review requires the native application".into())
    }

    #[cfg(not(target_arch = "wasm32"))]
    pub fn review_spot_point_set(&self, id: &str) -> Result<Value, String> {
        if let Some(reason) = self.history.busy() {
            return Err(reason.into());
        }
        if self.run_pending() || self.expression_preview().is_some() {
            return Err("Review requires settled model history outside expression preview".into());
        }
        let set = self.spot_point_sets()?.remove(id)
            .ok_or_else(|| format!("Missing spot point set {id}"))?;
        let stage = self.weldment_state().view;
        if set.points.is_empty() {
            return Ok(json!({"set":id,"stage":stage,"spots":[]}));
        }
        let request = serde_json::from_value(self.run_request_value())
            .map_err(|error| format!("Cannot read stock history: {error}"))?;
        let mut excluded = self.tool_bodies();
        excluded.extend(self.scene.solids().iter()
            .filter(|body| self.resistance_nugget(&body.name)).map(|body| body.name.clone()));
        let parts = brep_kernel::parts_library_map();
        let mut spots = std::thread::Builder::new().stack_size(32 * 1024 * 1024).spawn(move || {
            brep_kernel::install_parts_library(&parts);
            native::review_point_set(request, excluded, &set)
        }).map_err(|error| error.to_string())?.join()
            .map_err(|_| "Spot point set replay failed".to_owned())??;
        self.describe_stack_stock(&mut spots);
        Ok(json!({"set":id,"stage":stage,"spots":spots}))
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn describe_stack_stock(&self, spots: &mut [Value]) {
        let namespace = self.component_namespace();
        let mut attributes = std::collections::HashMap::new();
        for spot in spots {
            for layer in spot["layers"].as_array_mut().into_iter().flatten() {
                let name = layer["body"].as_str().unwrap_or_default().to_owned();
                let (chain, _) = namespace.split(&name);
                layer["occurrence"] = json!(chain.join(":"));
                layer["material"] = attributes.entry(name.clone()).or_insert_with(|| {
                    self.owning_part_attributes(&name).and_then(|a| a["Material"].as_str().map(|s|json!(s)))
                        .unwrap_or(Value::Null)
                }).clone();
            }
        }
    }
}

#[cfg(not(target_arch = "wasm32"))]
mod native {
    use super::*;
    use super::super::{SpotPointSet, SpotReviewPoint, SpotStockAttachment};
    use brep_kernel::{
        self as k, AddedSolid, AnalyticSurface, BrepSolid, FaceRecord, FeatureResult, PointClass,
        PolygonClass, RestoredSolid, Vec2, Vec3,
    };
    use std::collections::{BTreeMap, BTreeSet};

    // Geometric coincidence tolerance in model units, never a shop limit.
    const EPS: f64 = 1e-7;

    pub(super) fn review(request: k::HistoryRequest, index: usize, tools: BTreeSet<String>) -> Result<Vec<Value>, String> {
        let history = k::execute_history(&request);
        let descriptor = &request.features[index];
        let id = descriptor.input_params["id"].as_str().ok_or("Missing weld ID")?;
        let weld = history.results.iter().find(|r| r.id == id).ok_or("Spot weld unavailable in this view")?;
        if weld.suppressed_by.is_some() || weld.points.is_empty() && weld.error.is_none() {
            return Err(format!("{id} is suppressed or has no solved points"));
        }
        let stock = stock_before(&history.results, Some(id), &tools)?;
        let refs = k::reference_names(descriptor.input_params.get("seam"));
        let mut faces = stock.values().flat_map(|body| body.face_names.iter()
            .filter(|(_,name)| refs.contains(name)).map(move |(_,name)| (&body.name,name)));
        let (top, face) = faces.next().ok_or("Missing lap face on the solved stock")?;
        if faces.next().is_some() { return Err("Ambiguous lap face".into()); }
        let bodies = restore_stock(stock.values().copied())?;
        let outer = bodies.iter().find(|b| &b.name == top).into_iter()
            .flat_map(|b| &b.solid.shells).flat_map(|s| &s.faces)
            .find(|f| f.name.as_ref() == Some(face)).ok_or("Lap face is no longer resident")?;
        if !matches!(outer.surface.analytic(), Some(AnalyticSurface::Plane { .. })) {
            return Err("The selected lap face is not planar".into());
        }
        let prefix = format!("{id}:Spot");
        let mut spots = Vec::new();
        for (station, point) in weld.points.iter().filter(|(key,_)|key.starts_with(&prefix)) {
            let p = point.position;
            let foot = k::project_point_to_surface(&outer.surface,p)?;
            let normal = outer.surface.normal(foot.u,foot.v)?;
            let down = normal.scale(if outer.same_sense { -1. } else { 1. });
            let (rows, warnings) = station_stack(&bodies, top, p, down);
            spots.push(json!({"station":station,"point":[p.x,p.y,p.z],"inward":[down.x,down.y,down.z],
                "layers":rows,"warnings":warnings}));
        }
        if spots.is_empty() { return Err("No solved spot stations".into()); }
        Ok(spots)
    }

    pub(super) fn review_point_set(
        request: k::HistoryRequest,
        mut excluded: BTreeSet<String>,
        set: &SpotPointSet,
    ) -> Result<Vec<Value>, String> {
        let history = k::execute_history(&request);
        excluded.extend(history.results.iter().filter_map(|row| row.weld_custom_filler.clone()));
        let stock = stock_before(&history.results, None, &excluded)?;
        let bodies = restore_stock(stock.values().copied())?;
        let coincident = coincident_points(&set.points);
        set.points.iter().zip(coincident).map(|(row, other)| {
            let inward = row.unit_inward().ok_or("Invalid saved inward normal")?;
            let [x, y, z] = row.point;
            let point = Vec3 { x, y, z };
            let [x, y, z] = inward;
            let down = Vec3 { x, y, z };
            let (status, layers, mut warnings) = match &row.attachment {
                None => ("UNASSIGNED", Vec::new(), vec!["Assign a stock body and face".into()]),
                Some(anchor) => match check_attachment(&bodies, anchor, point, down) {
                    Ok(()) => {
                        let (layers, warnings) = station_stack(&bodies, &anchor.body, point, down);
                        ("ATTACHED", layers, warnings)
                    }
                    Err((status, warning)) => (status, Vec::new(), vec![warning]),
                },
            };
            if let Some(id) = other {
                warnings.push(format!("Coincident with {id}"));
            }
            Ok(json!({"station":row.id,"point":row.point,"inward":inward,
                "attachment":row.attachment,"status":status,"coincidentWith":other,
                "layers":layers,"warnings":warnings}))
        }).collect()
    }

    fn coincident_points(points: &[SpotReviewPoint]) -> Vec<Option<&str>> {
        let mut by_x: Vec<_> = (0..points.len()).collect();
        by_x.sort_by(|&a, &b| points[a].point[0].total_cmp(&points[b].point[0]));
        let mut coincident = vec![None; points.len()];
        for (index, &a) in by_x.iter().enumerate() {
            let [x, y, z] = points[a].point;
            for &b in &by_x[index + 1..] {
                let [bx, by, bz] = points[b].point;
                if bx - x > EPS {
                    break;
                }
                if (bx - x).hypot(by - y).hypot(bz - z) <= EPS {
                    coincident[a].get_or_insert(points[b].id.as_str());
                    coincident[b].get_or_insert(points[a].id.as_str());
                }
            }
        }
        coincident
    }

    fn check_attachment(
        bodies: &[RestoredSolid],
        anchor: &SpotStockAttachment,
        point: Vec3,
        down: Vec3,
    ) -> Result<(), (&'static str, String)> {
        let geometry_error = |error| ("ATTACHMENT_ERROR", error);
        let Some(body) = bodies.iter().find(|body| body.name == anchor.body) else {
            return Err(("MISSING_BODY", format!("Missing stock body {}", anchor.body)));
        };
        let mut faces = body.solid.shells.iter().flat_map(|s| &s.faces)
            .filter(|face| face.name.as_deref() == Some(anchor.face.as_str()));
        let Some(face) = faces.next() else {
            return Err(("MISSING_FACE", format!("Missing face {} on {}", anchor.face, anchor.body)));
        };
        if faces.next().is_some() {
            return Err(("AMBIGUOUS_FACE", format!("Face {} is ambiguous on {}", anchor.face, anchor.body)));
        }
        let Some(AnalyticSurface::Plane { origin, u_dir, v_dir, .. }) = face.surface.analytic() else {
            return Err(("NON_PLANAR", "Choose a planar stock face".into()));
        };
        let normal = u_dir.cross(*v_dir).normalized().map_err(geometry_error)?;
        let separation = point.sub(*origin).dot(normal).abs();
        if !separation.is_finite() || separation > EPS {
            return Err(("OFF_FACE", "The world point is off the attached plane".into()));
        }
        // The plane projector clamps to its carrier domain. A clamped foot may
        // lie on a valid trim even when the authored point is beyond the face.
        let foot = k::project_point_to_surface(&face.surface, point).map_err(geometry_error)?;
        let distance = foot.point.sub(point).length();
        if !distance.is_finite() || distance > EPS {
            return Err(("OUTSIDE_TRIM", "The world point is outside the attached face trim".into()));
        }
        match k::parameter_point_in_face(face, Vec2 { x: foot.u, y: foot.v }, EPS).map_err(geometry_error)? {
            PolygonClass::Inside => (),
            PolygonClass::Boundary => {
                return Err(("BOUNDARY", "The world point is on a trim boundary".into()));
            }
            _ => return Err(("OUTSIDE_TRIM", "The world point is outside the attached face trim".into())),
        }
        let inward = face.surface.normal(foot.u, foot.v).map_err(geometry_error)?.scale(if face.same_sense { -1. } else { 1. });
        let alignment = inward.dot(down);
        if !alignment.is_finite() || alignment < 1. - 1e-9 {
            return Err(("NORMAL_MISMATCH", "The supplied normal must point inward along the face normal".into()));
        }
        Ok(())
    }

    fn stock_before<'a>(
        results: &'a [FeatureResult],
        stop_before: Option<&str>,
        tools: &BTreeSet<String>,
    ) -> Result<BTreeMap<String, &'a AddedSolid>, String> {
        let mut stock = BTreeMap::new();
        for row in results {
            if let Some(error) = &row.error { return Err(format!("{}: {error}",row.id)); }
            if !row.unresolved.is_empty() { return Err(format!("{} has unresolved references",row.id)); }
            if stop_before == Some(row.id.as_str()) { break; }
            for name in &row.removed { stock.remove(name); }
            for body in &row.added {
                if tools.contains(&body.name) || k::is_weld_type(&row.feature_type) && !row.removed.contains(&body.name) {
                    continue;
                }
                stock.insert(body.name.clone(),body);
            }
        }
        Ok(stock)
    }

    fn restore_stock<'a>(stock: impl Iterator<Item = &'a AddedSolid>) -> Result<Vec<RestoredSolid>, String> {
        let names = stock.map(|body| (body.name.clone(), body.handle)).collect::<Vec<_>>();
        Ok(k::restore_solids(&k::snapshot_resident_solids(&names)?)?.solids)
    }

    fn station_stack(bodies: &[RestoredSolid], top: &str, p: Vec3, down: Vec3) -> (Vec<Value>, Vec<String>) {
        let mut warnings = Vec::new();
        let mut layers = Vec::new();
        for body in bodies {
            if let Err(reason) = trace(&body.solid,&body.name,p,down,&mut layers) {
                warnings.push(format!("{}: {reason}",body.name));
            }
        }
        layers.sort_by(|a,b| a.entry.total_cmp(&b.entry).then(a.body.cmp(b.body)));
        let mut uncertain = !warnings.is_empty();
        let mut joined = layers.first().is_some_and(|l|l.body == top && l.entry.abs() <= EPS);
        if !joined { warnings.push("Station is not on the selected outer face".into()); }
        let mut rows = Vec::new();
        for (i,layer) in layers.iter().enumerate() {
            let gap = layers.get(i+1).map(|next|next.entry-layer.exit);
            let interface = match gap {
                None => "END",
                Some(g) if g < -EPS => {
                    uncertain = true;
                    warnings.push(format!("Overlapping stock at {}",layer.body));
                    "OVERLAP"
                }
                Some(g) if g > EPS => {
                    warnings.push(format!("Gap after {}", layer.body));
                    "GAP"
                }
                _ => "CONTACT",
            };
            rows.push(json!({"body":layer.body,"entryFace":layer.from,"exitFace":layer.to,
                "entryMm":layer.entry,"exitMm":layer.exit,"thicknessMm":layer.exit-layer.entry,
                "edgeMm":layer.edge,"gapMm":gap.map(|g|g.max(0.)),"interface":interface,"inStack":joined}));
            joined &= interface == "CONTACT";
        }
        if rows.len()<2 { warnings.push("No second sheet along this normal".into()); }
        if uncertain {
            for row in &mut rows { row["inStack"] = false.into(); }
        }
        (rows, warnings)
    }

    struct Layer<'a> {
        body: &'a str, from: &'a str, to: &'a str, entry: f64, exit: f64, edge: f64,
    }

    fn edge_distance(body: &BrepSolid, face: &FaceRecord, p: Vec3) -> Result<f64,String> {
        let mut nearest = f64::INFINITY;
        for side in face.loops.iter().flat_map(|l| &l.coedges) {
            let edge = body.edges.iter().find(|e| e.id == side.edge_id).ok_or("Missing trim edge")?;
            nearest = nearest.min(k::nearest_point_on_edge(edge,p)?.sub(p).length());
        }
        if !nearest.is_finite() || nearest <= EPS { return Err("Ambiguous trim boundary".into()); }
        Ok(nearest)
    }

    fn trace<'a>(body: &'a BrepSolid, name: &'a str, p: Vec3, down: Vec3, layers: &mut Vec<Layer<'a>>) -> Result<(),String> {
        let mut hits = Vec::new();
        for face in body.shells.iter().flat_map(|s| &s.faces) {
            // The positive-weight control hull bounds every surface hit.
            let mut reach = 0_f64;
            for pole in face.surface.control_points.iter().flatten() {
                if pole.w <= 0. { return Err("Unsupported surface weights".into()); }
                reach = reach.max(pole.point()?.sub(p).dot(down));
            }
            if reach < EPS && !matches!(face.surface.analytic(), Some(AnalyticSurface::Plane { .. })) { continue; }
            let Some(AnalyticSurface::Plane { origin,u_dir,v_dir,.. }) = face.surface.analytic() else {
                let ray = k::make_line(p.sub(down),p.add(down.scale(reach+1.)))?;
                for hit in k::intersect_curve_surface(&ray,&face.surface,EPS)? {
                    if hit.point.sub(p).dot(down) >= -EPS && matches!(
                        k::parameter_point_in_face(face,Vec2{x:hit.u,y:hit.v},EPS)?,
                        PolygonClass::Inside | PolygonClass::Boundary) {
                        return Err("Curved interface on the station line".into());
                    }
                }
                continue;
            };
            let normal = u_dir.cross(*v_dir).normalized()?;
            let cosine = normal.dot(down);
            if cosine.abs() < 1e-10 { continue; }
            let distance = origin.sub(p).dot(normal)/cosine;
            if distance < -EPS { continue; }
            let at = p.add(down.scale(distance));
            let foot = k::project_point_to_surface(&face.surface,at)?;
            if foot.point.sub(at).length() > EPS { continue; }
            match k::parameter_point_in_face(face,Vec2{x:foot.u,y:foot.v},EPS)? {
                PolygonClass::Inside => (),
                PolygonClass::Boundary => return Err("Station on a trim boundary".into()),
                _ => continue,
            }
            if cosine.abs() < 1.-1e-9 { return Err("Inclined interface".into()); }
            let outward = face.surface.normal(foot.u,foot.v)?.scale(if face.same_sense {1.} else {-1.});
            hits.push((distance.max(0.), outward.dot(down)<0., face, edge_distance(body,face,at)?));
        }
        hits.sort_by(|a,b|a.0.total_cmp(&b.0));
        let mut verified = Vec::new();
        for pair in hits.chunks(2) {
            let [a,b] = pair else { return Err("Unpaired interface".into()) };
            if !a.1 || b.1 || b.0-a.0 <= EPS ||
                k::classify_point(p.add(down.scale((a.0+b.0)*0.5)),body,EPS)?.class != PointClass::In {
                return Err("Ambiguous sheet interval".into());
            }
            verified.push(Layer { body:name,from:a.2.name.as_deref().unwrap_or_default(),
                to:b.2.name.as_deref().unwrap_or_default(),entry:a.0,exit:b.0,edge:a.3.min(b.3) });
        }
        layers.extend(verified);
        Ok(())
    }
}
