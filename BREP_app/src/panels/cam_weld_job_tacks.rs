//! Tack-to-final geometry checks and the job's stable fit-up phase.
use super::{JointInput, Plan, Row};
use crate::ui_kit::Button;
use brep_render::brep_kernel::feature_pipeline::{FilletRun, FilletSide, JointRun};
use brep_render::engine_state::EngineState;
use eframe::egui;
use std::collections::{BTreeMap, HashMap};

fn faces(run: &FilletRun) -> [(&str, &str); 2] {
    let mut pair = [0, 1].map(|i| (run.joint.solids[i].as_str(), run.joint.faces[i].as_str()));
    pair.sort_unstable();
    pair
}

fn check_geometry(
    tack: &JointInput,
    final_weld: &JointInput,
    tack_runs: &[&FilletRun],
    final_runs: &[&FilletRun],
) -> Result<(), String> {
    let Some(model) = final_runs.first() else {
        return Err(format!(
            "Final weld {} has no verified fillet runs",
            final_weld.weld
        ));
    };
    if tack_runs.is_empty() {
        return Err(
            "Tack-first jobs require one straight, fitted, one-sided seam with every tack present"
                .into(),
        );
    }
    if tack.seams.len() != 1 || tack.seams != final_weld.seams {
        return Err(format!(
            "Select the same directed seam as final weld {}",
            final_weld.weld
        ));
    }
    let wrong_root = || {
        format!(
            "Select the same straight, one-sided supported root as final weld {}",
            final_weld.weld
        )
    };
    let JointRun::Line { displacement } = model.joint.run else {
        return Err(wrong_root());
    };
    let direction = displacement.normalized().map_err(|_| wrong_root())?;
    let origin = model.joint.root;
    let tolerance = brep_cam::Tolerance::default();
    let interval = |run: &&FilletRun| {
        let JointRun::Line { displacement } = run.joint.run else {
            return Err(wrong_root());
        };
        let along = displacement.normalized().map_err(|_| wrong_root())?;
        let start = run.joint.root.sub(origin);
        if run.side != FilletSide::Near
            || run.pass != 1
            || faces(run) != faces(model)
            || along.cross(direction).length() > tolerance.angle_eps
            || along.dot(direction) <= 0.0
            || start.cross(direction).length() > tolerance.distance_eps
            || start.add(displacement).cross(direction).length() > tolerance.distance_eps
        {
            return Err(wrong_root());
        }
        Ok([start.dot(direction), start.add(displacement).dot(direction)])
    };
    let final_spans = final_runs
        .iter()
        .map(interval)
        .collect::<Result<Vec<_>, _>>()?;
    for run in tack_runs {
        let [from, to] = interval(run)?;
        if final_spans
            .iter()
            .any(|&[start, end]| to.min(end) - from.max(start) > tolerance.distance_eps)
        {
            return Err(format!(
                "Tack {} overlaps deposition on final weld {}",
                run.bead, final_weld.weld
            ));
        }
    }
    Ok(())
}

pub(super) fn prepare(
    state: &EngineState,
    plan: &Plan,
    tack_for: &BTreeMap<String, String>,
    joints: &mut [JointInput],
) -> Vec<String> {
    if tack_for.is_empty() {
        return Vec::new();
    }
    let by_id: BTreeMap<_, _> = joints
        .iter()
        .enumerate()
        .map(|(index, joint)| (joint.weld.clone(), index))
        .collect();
    let mut tack_runs = BTreeMap::<&str, Vec<&FilletRun>>::new();
    for run in state.fitted_tack_runs() {
        tack_runs.entry(&run.joint.id).or_default().push(run);
    }
    let mut fillet_runs = BTreeMap::<&str, Vec<&FilletRun>>::new();
    for run in state.fitted_fillet_runs() {
        fillet_runs.entry(&run.joint.id).or_default().push(run);
    }
    let mut issues = Vec::new();
    for (id, target) in tack_for {
        let Some(index) = by_id
            .get(id)
            .copied()
            .filter(|&i| joints[i].kind.as_deref() == Some("WELD.TACK"))
        else {
            issues.push(format!(
                "{id} is not a modeled tack in the fabrication order"
            ));
            continue;
        };
        let check = (|| {
            let final_weld = by_id
                .get(target)
                .map(|&i| &joints[i])
                .filter(|joint| joint.kind.as_deref() == Some("WELD"))
                .ok_or_else(|| {
                    format!("Final weld {target} is not a fillet in the fabrication order")
                })?;
            if let Some(procedure) = plan.assignments.get(id) {
                if plan.assignments.get(target) == Some(procedure) {
                    return Err(format!(
                        "Tack needs an approved procedure revision separate from final weld {target} ({procedure})"
                    ));
                }
            }
            check_geometry(
                &joints[index],
                final_weld,
                tack_runs.get(id.as_str()).map_or(&[], Vec::as_slice),
                fillet_runs.get(target.as_str()).map_or(&[], Vec::as_slice),
            )
        })();
        joints[index].tack_for = Some(target.clone());
        joints[index].tack_issue = check.err();
    }
    joints.sort_by_key(|joint| joint.tack_for.is_none());
    issues
}

pub(super) fn edit(
    ui: &mut egui::Ui,
    state: &EngineState,
    tack_for: &mut BTreeMap<String, String>,
    prefix: &str,
    hits: &mut HashMap<String, egui::Rect>,
) {
    let ids = |kind: &str| {
        state
            .history
            .features()
            .iter()
            .filter(move |f| f["type"] == kind)
            .filter_map(|f| f["inputParams"]["id"].as_str())
            .collect::<Vec<_>>()
    };
    let tacks = ids("WELD.TACK");
    if tacks.is_empty() && tack_for.is_empty() {
        return;
    }
    let phase = ui.collapsing("Tack phase", |ui| {
        let fillets = ids("WELD");
        for tack in &tacks {
            let mut target = tack_for.get(*tack).cloned();
            ui.horizontal(|ui| {
                ui.label(*tack);
                let picker = egui::ComboBox::from_id_salt(("tack-final", tack))
                    .selected_text(target.as_deref().unwrap_or("Choose final fillet"))
                    .show_ui(ui, |ui| {
                        let clear = ui.selectable_value(&mut target, None, "Unassigned");
                        hits.insert(format!("{prefix}:tack:{tack}:clear"), clear.rect);
                        for &weld in &fillets {
                            let option = ui.selectable_value(&mut target, Some(weld.into()), weld);
                            hits.insert(format!("{prefix}:tack:{tack}:final:{weld}"), option.rect);
                        }
                    });
                hits.insert(format!("{prefix}:tack:{tack}"), picker.response.rect);
            });
            if let Some(target) = target {
                tack_for.insert((*tack).to_owned(), target);
            } else {
                tack_for.remove(*tack);
            }
        }
        tack_for.retain(|id, _| {
            if tacks.contains(&id.as_str()) {
                return true;
            }
            let remove = ui.add(Button::new(&format!("Remove pairing for {id}")));
            hits.insert(format!("{prefix}:tack:{id}:remove"), remove.rect);
            !remove.clicked()
        });
    });
    hits.insert(format!("{prefix}:tack-phase"), phase.header_response.rect);
}

pub(super) fn show_pairing(ui: &mut egui::Ui, row: &Row) {
    if let Some(target) = &row.tack_for {
        ui.label(format!("Tack phase · prepares {target}"));
        if let Some(stations) = &row.tack_stations {
            let spans = stations
                .iter()
                .map(|[from, to]| format!("{from:.2}–{to:.2}"))
                .collect::<Vec<_>>();
            ui.label(format!("Modeled tack stations (mm) · {}", spans.join(", ")));
        }
    }
}
