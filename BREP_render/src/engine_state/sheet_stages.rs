//! A stage belongs to a placement. Rebuild each distinct stage once per
//! projection and let the ordinary sheet cache own the finished drawing.
use super::EngineState;
use crate::sheets::{Sheet, frame::FrameDrawing, project::{SheetDrawing, SheetText, StageModel, Stages}};

impl EngineState {
    pub(super) fn sheet_stages(&self, sheet: &Sheet) -> Stages {
        let mut stages = Stages::new();
        for stage in sheet.views.iter().filter_map(|p| p.stage.as_ref()) {
            stages.entry(stage.clone()).or_insert_with(|| self.replay_stage(stage));
        }
        stages
    }

    #[cfg(target_arch = "wasm32")]
    fn replay_stage(&self, _: &str) -> Result<StageModel, String> {
        Err("Fabrication stage replay requires the native application".into())
    }

    #[cfg(not(target_arch = "wasm32"))]
    fn replay_stage(&self, stage: &str) -> Result<StageModel, String> {
        use brep_kernel::feature_pipeline::weldment::View;
        let mut request: brep_kernel::HistoryRequest = serde_json::from_value(self.run_request_value())
            .map_err(|e| format!("Cannot read stage history: {e}"))?;
        let view = match stage {
            "AS_STOCK" => {
                for f in &mut request.features {
                    if brep_kernel::is_weld_type(&f.feature_type) {
                        f.input_params["suppress"] = true.into();
                    }
                }
                View::Prepared
            }
            "PREPARED" => View::Prepared,
            "AS_WELDED" => View::AsWelded,
            "AS_MACHINED" => View::AsMachined,
            _ => return Err(format!("Unknown fabrication stage {stage}")),
        };
        request.weldment.get_or_insert_with(Default::default).view = view;
        let library = brep_kernel::parts_library_map();
        // Kernel handles, caches and the part store are thread-local. Capture
        // the exact topology here before that store goes away.
        std::thread::Builder::new().stack_size(32 * 1024 * 1024).spawn(move || {
            brep_kernel::install_parts_library(&library);
            let (mut scene, report) = crate::pipeline::scene_from_history(&request)?;
            let errors = [report.feature_errors, report.display_errors, report.unresolved].concat();
            if !errors.is_empty() {
                return Err(errors.join(", "));
            }
            let names: Vec<_> = scene.solids().iter().filter(|s| !s.is_sketch)
                .map(|s| (s.name.clone(), s.source_handle)).collect();
            let mut volumes = std::collections::BTreeMap::new();
            if !names.is_empty() {
                let payload = brep_kernel::snapshot_resident_solids(&names)?;
                for body in brep_kernel::restore_solids(&payload)?.solids {
                    let handle = scene.solid(&body.name).ok_or("Missing stage display")?.source_handle;
                    let volume = brep_kernel::solid_mass_properties(&body.solid)?.volume.abs();
                    if !volume.is_finite() || !scene.set_exact_solid(&body.name, handle, body.solid) {
                        return Err(format!("Cannot measure {}", body.name));
                    }
                    volumes.insert(body.name, volume);
                }
                if volumes.len() != names.len() {
                    return Err("Incomplete stage geometry".into());
                }
            }
            Ok(StageModel { scene, report: report.pmi, volumes, member_bends: report.member_bends })
        }).map_err(|e| e.to_string())?.join().map_err(|_| "Stage replay failed".to_string())?
    }
}

pub(super) fn label_stages(sheet: &Sheet, drawing: &mut SheetDrawing) {
    for (placed, view) in sheet.views.iter().zip(&drawing.views) {
        let Some(stage) = &view.stage else { continue };
        let frame = drawing.frame.get_or_insert_with(|| FrameDrawing {
            lines: vec![], texts: vec![], revision_table: None,
        });
        let mut y = view.bounds[3] + 5.;
        let mut line = |text| {
            frame.texts.push(SheetText::flat(text, [view.bounds[0], y], 2.5));
            y += 4.;
        };
        line(stage.replace('_', " "));
        if !view.error.is_empty() {
            line(view.error.clone());
        } else if placed.stage_table {
            line("Body    Volume (mm³)".into());
            for (name, volume) in &view.stage_volumes {
                line(format!("{name}    {volume:.3}"));
            }
        }
    }
}
