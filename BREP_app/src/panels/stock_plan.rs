use crate::ui_kit::Button;
use brep_render::engine_state::{
    EngineState,
    stock_plan::{StockEntry, StockInput, StockKind},
};
use std::collections::HashMap;

fn measure(ui: &mut egui::Ui, label: &str, length: &mut f64) {
    ui.horizontal(|ui| {
        ui.label(label);
        ui.add(egui::DragValue::new(length).range(0.0..=1e9).speed(0.1));
    });
}

pub(super) fn show(
    ui: &mut egui::Ui,
    state: &mut EngineState,
    document_id: u64,
    hits: &mut HashMap<String, egui::Rect>,
) {
    let pane = ui.collapsing("Stock plan", |ui| {
        let report = match state.stock_plan() {
            Ok(report) => report,
            Err(reason) => {
                ui.label(reason);
                return;
            }
        };
        let saved = report.plan.as_ref().map(|plan| plan.input.clone());
        let id = ui.id().with(("stock-inventory", document_id));
        type Draft = (Option<StockInput>, StockInput);
        let mut draft = ui
            .data(|data| data.get_temp::<Draft>(id))
            .filter(|(original, _)| original == &saved)
            .map(|(_, draft)| draft)
            .unwrap_or_else(|| saved.clone().unwrap_or_default());
        if report.issue_status != "CURRENT" {
            ui.label("Issue current member marks before planning stock.");
        }
        measure(ui, "Saw kerf (mm)", &mut draft.kerf_mm);
        measure(ui, "Trim at each bar end (mm)", &mut draft.end_trim_mm);
        measure(ui, "Minimum usable remnant (mm)", &mut draft.min_remnant_mm);
        let mut remove = None;
        for (index, entry) in draft.entries.iter_mut().enumerate() {
            ui.push_id(index, |ui| {
                ui.horizontal(|ui| {
                    crate::form::text_input(ui, &mut entry.name, 128.0);
                    if ui.small_button("Remove").clicked() {
                        remove = Some(index);
                    }
                });
                let label = |group: &brep_render::engine_state::stock_plan::StockGroup| {
                    let material = if group.material.is_empty() {
                        "Unspecified material"
                    } else {
                        &group.material
                    };
                    let same_label = report.groups.iter().any(|other| {
                        other.key != group.key
                            && other.profile == group.profile
                            && other.material == group.material
                    });
                    if same_label {
                        format!("{} · {material} · {}", group.profile, group.key)
                    } else {
                        format!("{} · {material}", group.profile)
                    }
                };
                let selected = report
                    .groups
                    .iter()
                    .find(|group| group.key == entry.group)
                    .map_or_else(|| "Choose profile and material".into(), label);
                egui::ComboBox::from_id_salt("stock-group")
                    .selected_text(selected)
                    .show_ui(ui, |ui| {
                        for group in &report.groups {
                            ui.selectable_value(&mut entry.group, group.key.clone(), label(group))
                                .on_hover_text(&group.key);
                        }
                    });
                ui.horizontal(|ui| {
                    ui.selectable_value(&mut entry.kind, StockKind::Bar, "Bar");
                    ui.selectable_value(&mut entry.kind, StockKind::Remnant, "Remnant");
                });
                measure(ui, "Length (mm)", &mut entry.length_mm);
                ui.horizontal(|ui| {
                    ui.label("Quantity on hand");
                    ui.add(egui::DragValue::new(&mut entry.quantity));
                });
                ui.separator();
            });
        }
        if let Some(index) = remove {
            draft.entries.remove(index);
        }
        let can_add = draft.entries.len() < 256 && !report.groups.is_empty();
        if ui.add(Button::new("Add stock").enabled(can_add)).clicked() {
            let name = (1..)
                .map(|number| format!("Stock {number}"))
                .find(|name| !draft.entries.iter().any(|entry| &entry.name == name))
                .unwrap();
            draft.entries.push(StockEntry {
                name,
                group: report.groups[0].key.clone(),
                kind: StockKind::Bar,
                length_mm: 0.0,
                quantity: 1,
            });
        }
        let can_save = report.issue_status == "CURRENT"
            && !report.groups.is_empty()
            && state.history.locked().is_none();
        let response = ui.add(Button::primary("Save stock plan").enabled(can_save));
        hits.insert("bom:stock-plan:save".into(), response.rect);
        if response.clicked() {
            match state.save_stock_plan(report.issue_revision.unwrap_or_default(), draft.clone()) {
                Ok(_) => {
                    ui.data_mut(|data| data.remove::<Draft>(id));
                    return;
                }
                Err(reason) => state.push_notice(reason),
            }
        }
        if saved.as_ref().is_some_and(|saved| saved != &draft) {
            ui.label("Inventory edits are unsaved.");
        }
        ui.data_mut(|data| data.insert_temp(id, (saved, draft)));
        let Some(plan) = report.plan else { return };
        let mm = |n| brep_render::formatting::compact_decimal(n, 4);
        ui.strong(format!(
            "{} · Issue {}",
            report.plan_status, plan.issue_revision
        ));
        let waste = plan
            .waste_percent
            .map_or_else(|| "—".into(), |percent| format!("{}%", mm(percent)));
        ui.label(format!(
            "{} bars · {waste} waste · {} shortages",
            plan.used_bars.len(),
            plan.shortages.len()
        ));
        if ui.button("Copy stock plan CSV").clicked() {
            match state.export_stock_plan_csv() {
                Ok((csv, _)) => ui.ctx().copy_text(csv),
                Err(reason) => state.push_notice(reason),
            }
        }
        egui::ScrollArea::vertical()
            .max_height(230.0)
            .id_salt("stock-plan-result")
            .show(ui, |ui| {
                for shortage in &plan.shortages {
                    let cut = &shortage.cut;
                    ui.label(format!(
                        "Shortage · {} / {} · {} · {}",
                        cut.blank, cut.piece, cut.member, shortage.reason
                    ));
                }
                for bar in &plan.used_bars {
                    ui.collapsing(
                        format!(
                            "{} #{} · {} mm · Remnant {} mm · Waste {} mm",
                            bar.entry,
                            bar.number,
                            mm(bar.length_mm),
                            mm(bar.remnant_mm),
                            mm(bar.waste_mm)
                        ),
                        |ui| {
                            for cut in &bar.cuts {
                                ui.label(format!(
                                    "{} / {} · {} mm · {}° ↻ {}° / {}° ↻ {}°",
                                    cut.blank,
                                    cut.piece,
                                    mm(cut.consumed_mm),
                                    mm(cut.angle_deg[0]),
                                    mm(cut.clock_deg[0]),
                                    mm(cut.angle_deg[1]),
                                    mm(cut.clock_deg[1])
                                ));
                            }
                        },
                    );
                }
                for member in &plan.excluded {
                    ui.label(format!("{member} · Outside straight-member stock"));
                }
            });
    });
    hits.insert("bom:stock-plan".into(), pane.header_response.rect);
}
