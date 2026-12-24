//! The Welding BOM's view of the engine-owned clash review.

use brep_render::brep_kernel::feature_pipeline::weldment::View;
use brep_render::engine_state::{EngineState, WeldClashKind, WeldClashPhase};
use std::collections::HashMap;

enum Action {
    Start,
    Cancel(u64),
    Locate(u64, usize),
}

pub(super) fn show(
    ui: &mut egui::Ui,
    state: &mut EngineState,
    hits: &mut HashMap<String, egui::Rect>,
) {
    if state.settings.workbench != crate::workbench::welding::WELDING.id {
        state.clear_weld_clash_witness();
        return;
    }
    state.refresh_weld_clash();
    let mut action = None;
    let header = ui.collapsing("Weld clash review", |ui| {
        let report = state.weld_clash_report();
        let running = report.is_some_and(|report| report.phase.running());
        ui.horizontal_wrapped(|ui| {
            let stage = report.filter(|r| r.phase != WeldClashPhase::Stale)
                .map_or_else(|| state.weldment_state().view, |r| r.stage);
            ui.label(match stage {
                View::Prepared => "Prepared",
                View::AsWelded => "As welded",
                View::AsMachined => "As machined",
            });
            if let Some(report) = report.filter(|_| running) {
                let cancel = ui.add(crate::ui_kit::Button::new("Cancel"));
                hits.insert("bom:weld-clash:cancel".into(), cancel.rect);
                if cancel.clicked() {
                    action = Some(Action::Cancel(report.job));
                }
            } else {
                let start = ui.add_enabled(!state.run_pending(), crate::ui_kit::Button::new("Check weld clashes"))
                    .on_hover_text("Check weld deposits against other welds and unrelated solids, including hidden bodies.");
                hits.insert("bom:weld-clash:start".into(), start.rect);
                if start.clicked() {
                    action = Some(Action::Start);
                }
            }
        });
        let Some(report) = report else { return };
        if let Some(message) = &report.message {
            ui.label(message);
        }
        if report.phase == WeldClashPhase::Stale {
            return;
        }
        ui.small(format!("{} candidate · {} exact-checked · {} skipped",
            report.candidate_pairs, report.exact_checked_pairs, report.skipped_pairs))
            .on_hover_text("Skipped pairs include separated bounds, intended contacts, beads of the same weld and unavailable operands.");
        match report.phase {
            WeldClashPhase::Planning => {
                ui.horizontal(|ui| {
                    ui.spinner();
                    ui.label("Planning pairs from solid bounds");
                });
            }
            WeldClashPhase::Checking => {
                let fraction = report.exact_checked_pairs as f32 / report.candidate_pairs.max(1) as f32;
                ui.add(egui::ProgressBar::new(fraction).text(format!(
                    "Checking {}/{}", report.exact_checked_pairs, report.candidate_pairs)));
            }
            WeldClashPhase::Complete if report.findings.is_empty() => {
                let text = if report.joints.iter().all(|joint| joint.beads.is_empty()) {
                    "No modeled weld beads to check."
                } else {
                    "No clash findings in the reviewed stage."
                };
                ui.label(text);
            }
            _ => {}
        }

        if !report.findings.is_empty() {
            let row_height = ui.text_style_height(&egui::TextStyle::Body)
                .max(ui.spacing().interact_size.y);
            egui::ScrollArea::vertical().id_salt("weld-clash-rows").max_height(175.0)
                .show_rows(ui, row_height, report.findings.len(), |ui, range| {
                    for index in range {
                        let finding = &report.findings[index];
                        let kind = match finding.kind {
                            WeldClashKind::Overlap => "Clash",
                            WeldClashKind::Touching => "Contact",
                            WeldClashKind::Unverified => "Unverified",
                            WeldClashKind::MissingBead => "Missing bead",
                            WeldClashKind::MissingParticipant => "Missing mating body",
                            WeldClashKind::MissingGeometry => "Missing geometry",
                            WeldClashKind::AmbiguousOwnership => "Ambiguous ownership",
                        };
                        let mut text = match finding.operands.as_slice() {
                            [a, b] => format!("{kind} · {} / {}", a.body, b.body),
                            [a] => format!("{kind} · {}", a.body),
                            _ => format!("{kind} · {}", finding.welds.join(", ")),
                        };
                        if let Some(volume) = finding.volume_mm3 {
                            text = format!("{volume:.6} mm³ · {text}");
                        }
                        let can_locate = report.phase == WeldClashPhase::Complete && !finding.operands.is_empty();
                        let sense = if can_locate { egui::Sense::click() } else { egui::Sense::hover() };
                        let row = ui.add_sized([ui.available_width(), row_height],
                            egui::Label::new(text).truncate().sense(sense))
                            .on_hover_ui(|ui| {
                                ui.label(&finding.message);
                                for operand in &finding.operands {
                                    let mut name = operand.body.clone();
                                    if let Some(owner) = operand.weld.as_ref().or(operand.occurrence.as_ref()) {
                                        name.push_str(&format!(" · {owner}"));
                                    }
                                    if operand.hidden {
                                        name.push_str(" · hidden");
                                    }
                                    ui.label(name);
                                }
                                if let Some([x, y, z]) = finding.witness_mm {
                                    ui.label(format!("Witness ({x:.4}, {y:.4}, {z:.4}) mm"));
                                }
                            });
                        if can_locate {
                            hits.insert(format!("bom:weld-clash:row:{index}"), row.rect);
                            if row.clicked() {
                                action = Some(Action::Locate(report.job, index));
                            }
                        }
                    }
                });
        }
        ui.collapsing("Intended mating contacts", |ui| {
            let row_height = ui.text_style_height(&egui::TextStyle::Body);
            egui::ScrollArea::vertical().id_salt("weld-clash-mates").max_height(115.0)
                .show_rows(ui, row_height, report.joints.len(), |ui, range| {
                    for joint in &report.joints[range] {
                        let mates = joint.intended_contacts.iter()
                            .map(|part| if part.present { part.solid.clone() } else { format!("{} (missing)", part.solid) })
                            .collect::<Vec<_>>();
                        let list = if mates.is_empty() { "No solved mating bodies".into() } else { mates.join(", ") };
                        let text = format!("{} · {list}", joint.weld);
                        ui.add(egui::Label::new(&text).truncate()).on_hover_text(&text);
                    }
                });
        });
    });
    hits.insert("bom:weld-clash".into(), header.header_response.rect);
    if header.body_returned.is_none() {
        state.clear_weld_clash_witness();
    }
    let result = match action {
        Some(Action::Start) => state.start_weld_clash(None).map(|_| ()),
        Some(Action::Cancel(id)) => state.cancel_weld_clash(id),
        Some(Action::Locate(id, index)) => {
            state.locate_weld_clash(id, index);
            Ok(())
        }
        None => Ok(()),
    };
    if let Err(error) = result {
        state.push_notice(error);
    }
}
