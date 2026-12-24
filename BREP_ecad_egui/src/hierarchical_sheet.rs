use super::{Editor, Tool, View};
use brep_ecad_core::hierarchy::{Page, PortShape};
use std::collections::BTreeMap;
use brep_ecad_core::{Document, Netlist, Point, Uuid};
use egui::{Color32, PointerButton, Rect, Sense, Stroke, StrokeKind, Vec2};

#[derive(Default)]
pub(crate) struct HierarchyEditor {
    page: Page,
    /// The full document while the existing canvas edits a page-local drawing.
    full: Option<Document>,
    /// An unfinished canvas gesture, carried between frames.
    draft: Option<Document>,
    open_child: Option<Page>,
    navigation_hits: Vec<(String, Rect)>,
    canvas: Option<Rect>,
    fit_page: bool,
    symbol_drag: Option<(Uuid, Vec2)>,
}

impl Editor {
    pub(crate) fn on_schematic_page<R>(&mut self, operation: impl FnOnce(&mut Self) -> R) -> R {
        if self.hierarchy.full.is_some() || self.view == View::Board || self.wiring() {
            return operation(self);
        }
        let Some(drawing) = self
            .hierarchy
            .draft
            .take()
            .or_else(|| self.document.schematic_page(self.hierarchy.page))
        else {
            return operation(self);
        };
        self.hierarchy.full = Some(std::mem::replace(&mut self.document, drawing));
        let result = operation(self);
        let full = self
            .hierarchy
            .full
            .take()
            .expect("the page owns its source document");
        let drawing = std::mem::replace(&mut self.document, full);
        if self.view == View::Board {
            self.sync_board();
        } else if self.drag.is_some() || self.path_drag.is_some() || self.group_drag.is_some() {
            self.hierarchy.draft = Some(drawing);
        }
        if let Some(page) = self.hierarchy.open_child.take() {
            self.select_schematic_page(page);
        }
        result
    }

    pub(crate) fn reset_schematic_page(&mut self, document: &Document) {
        if self.document.schematic_hierarchy_root() != document.schematic_hierarchy_root()
            || (self.hierarchy.page != Page::Root
                && !document
                    .schematic_children()
                    .any(|child| child.page == self.hierarchy.page))
        {
            self.hierarchy.page = Page::Root;
            self.hierarchy.fit_page = document.schematic_hierarchy_root().is_some();
        }
        self.hierarchy.draft = None;
        self.hierarchy.symbol_drag = None;
    }

    pub(crate) fn select_schematic_page(&mut self, page: Page) {
        if self.document.schematic_hierarchy_root().is_none()
            || self.hierarchy.page == page
            || (page != Page::Root
                && !self
                    .document
                    .schematic_children()
                    .any(|child| child.page == page))
        {
            return;
        }
        self.cancel();
        self.hierarchy.page = page;
        self.hierarchy.draft = None;
        self.hierarchy.symbol_drag = None;
        self.hierarchy.fit_page = true;
        self.select_only(None);
        self.context_terminal = None;
        self.notice = None;
        self.note = None;
    }

    pub(crate) fn schematic_navigation(&mut self, ui: &mut egui::Ui) {
        self.hierarchy.navigation_hits.clear();
        self.hierarchy.canvas = None;
        if self.wiring() {
            return;
        }
        if self.document.schematic_hierarchy_root().is_none() {
            return;
        }
        let children: Vec<_> = self
            .document
            .schematic_children()
            .map(|child| {
                let (key, title) = match child.page {
                    Page::Child => ("hierarchy:child".to_owned(), child.name.to_owned()),
                    _ => (
                        format!("hierarchy:instance:{}", child.id),
                        format!("{} ({})", child.name, child.page_number),
                    ),
                };
                (child.page, key, title)
            })
            .collect();
        ui.horizontal_wrapped(|ui| {
            let root = ui.selectable_label(self.hierarchy.page == Page::Root, "Root sheet");
            self.hierarchy
                .navigation_hits
                .push(("hierarchy:root".into(), root.rect));
            if root.clicked() {
                self.select_schematic_page(Page::Root);
            }
            for (page, key, title) in children {
                let child = ui.selectable_label(self.hierarchy.page == page, title);
                self.hierarchy.navigation_hits.push((key, child.rect));
                if child.clicked() {
                    self.select_schematic_page(page);
                }
            }
        });
    }

    pub(crate) fn record_hierarchy_canvas(&mut self, canvas: Rect) {
        if self.editing_schematic_page() {
            self.hierarchy.canvas = Some(canvas);
            if std::mem::take(&mut self.hierarchy.fit_page) {
                self.fit(canvas.size());
            }
        }
    }

    pub(crate) fn hierarchy_canvas(&self) -> Option<Rect> {
        self.hierarchy.canvas
    }

    pub(crate) fn hierarchy_hits(&self) -> Vec<(String, Rect)> {
        self.hierarchy.navigation_hits.clone()
    }

    pub(crate) fn repeated_sheet_bounds(&self) -> impl Iterator<Item = Point> + '_ {
        self.hierarchy
            .full
            .iter()
            .filter(|full| self.hierarchy.page == Page::Root && full.repeated_hierarchy.is_some())
            .flat_map(|full| full.schematic_children())
            .flat_map(|child| [child.symbol.min, child.symbol.max])
    }

    pub(crate) fn active_netlist(&self) -> Netlist {
        self.hierarchy.full.as_ref().map_or_else(
            || self.document.netlist(),
            |full| full.netlist_on_page(self.hierarchy.page),
        )
    }

    pub(crate) fn projected_netlist(&self, drawing: Document) -> Option<Netlist> {
        let Some(mut full) = self.hierarchy.full.clone() else {
            return Some(drawing.netlist());
        };
        full.apply_schematic_page(self.hierarchy.page, drawing, None)
            .ok()?;
        Some(full.netlist_on_page(self.hierarchy.page))
    }

    pub(crate) fn active_erc(&self) -> Vec<brep_ecad_core::erc::ErcFinding> {
        let full = self.hierarchy.full.as_ref().unwrap_or(&self.document);
        if full.schematic_hierarchy_root().is_some() {
            full.erc_on_page(self.hierarchy.page)
        } else {
            full.erc()
        }
    }

    pub(crate) fn editing_schematic_page(&self) -> bool {
        self.hierarchy.full.is_some()
    }

    pub(crate) fn schematic_drawing_for_hits(&self) -> Option<Document> {
        if self.view == View::Board || self.wiring() {
            return None;
        }
        self.hierarchy
            .draft
            .clone()
            .or_else(|| self.document.schematic_page(self.hierarchy.page))
    }

    pub(crate) fn history_on_page(&mut self, redo: bool) {
        let target = self.hierarchy.full.as_mut().unwrap_or(&mut self.document);
        if redo {
            self.history.redo(target);
        } else {
            self.history.undo(target);
        }
        self.hierarchy.draft = None;
        if let Some(full) = &self.hierarchy.full {
            self.document = full
                .schematic_page(self.hierarchy.page)
                .expect("the history keeps its schematic pages");
        }
    }

    pub(crate) fn commit_schematic_page(
        &mut self,
        before: Document,
        coalesce: Option<String>,
        moved_symbol: Option<(Page, Point)>,
    ) -> bool {
        let full = self
            .hierarchy
            .full
            .as_mut()
            .expect("the edited page has a full document");
        let previous = full.clone();
        let drawing = self.document.clone();
        let applied = if let Some((child, offset)) = moved_symbol {
            full.apply_schematic_sheet_move(drawing, child, offset)
        } else {
            full.apply_schematic_page(self.hierarchy.page, drawing, None)
        };
        if let Err(error) = applied {
            self.document = before;
            self.notice = Some(error);
            return false;
        }
        if !previous
            .components
            .iter()
            .map(|component| component.id)
            .eq(full.components.iter().map(|component| component.id))
        {
            full.sync_board();
        }
        if &previous != full {
            self.changed = true;
            self.board_view.violations = None;
            self.history.record(previous, full);
            self.note_change(coalesce);
        }
        true
    }

    /// The sheet pins drawn on the page open now, by label id, with their
    /// shapes: the root page shows each child sheet's pins on its edge.
    pub(crate) fn sheet_pin_shapes(&self) -> BTreeMap<Uuid, PortShape> {
        let Some(full) = self.hierarchy.full.as_ref() else {
            return BTreeMap::new();
        };
        if self.hierarchy.page != Page::Root {
            return BTreeMap::new();
        }
        full.schematic_children()
            .flat_map(|child| child.symbol.pins.iter().map(|pin| (pin.id, pin.shape.clone())))
            .collect()
    }

    pub(crate) fn paint_sheet_symbols(
        &mut self,
        ui: &egui::Ui,
        painter: &egui::Painter,
        canvas: Rect,
    ) {
        let Some(full) = self.hierarchy.full.as_ref() else {
            return;
        };
        if self.hierarchy.page != Page::Root {
            return;
        }
        let children: Vec<_> = full
            .schematic_children()
            .map(|child| {
                (
                    child.page,
                    child.id,
                    child.name.to_owned(),
                    child.symbol.clone(),
                )
            })
            .collect();
        for (page, id, name, symbol) in children {
            self.paint_sheet_symbol(ui, painter, canvas, (page, id, name, symbol));
        }
    }

    fn paint_sheet_symbol(
        &mut self,
        ui: &egui::Ui,
        painter: &egui::Painter,
        canvas: Rect,
        (page, id, name, symbol): (Page, Uuid, String, brep_ecad_core::hierarchy::SheetSymbol),
    ) {
        let rect = Rect::from_two_pos(
            self.screen(symbol.min, canvas),
            self.screen(symbol.max, canvas),
        );
        let header = Rect::from_min_max(
            rect.min,
            egui::pos2(rect.max.x, rect.min.y + rect.height().min(20.)),
        );
        let response = ui.interact(
            header,
            ui.make_persistent_id(("child-sheet", id)),
            Sense::click_and_drag(),
        );
        if let Some(delta) = response.total_drag_delta() {
            self.hierarchy.symbol_drag = Some((id, delta));
        }
        let delta = self
            .hierarchy
            .symbol_drag
            .filter(|(dragged, _)| *dragged == id && self.tool == Tool::Select)
            .map_or(Vec2::ZERO, |(_, delta)| delta);
        let shifted = rect.translate(delta);
        let ink = Color32::from_rgb(126, 188, 219);
        painter.rect_filled(shifted, 2., Color32::from_rgb(30, 49, 65));
        painter.rect_stroke(shifted, 2., Stroke::new(1., ink), StrokeKind::Inside);
        // The sheet's name sits on its top edge, outside, as KiCad draws it, so
        // a short sheet's first pin name never runs into it.
        painter.text(
            sheet_name_anchor(shifted),
            egui::Align2::LEFT_BOTTOM,
            name,
            egui::FontId::proportional(12.),
            ink,
        );
        if self.tool == Tool::Select && response.double_clicked() {
            self.hierarchy.open_child = Some(page);
        }
        if response.drag_stopped_by(PointerButton::Primary) {
            self.hierarchy.symbol_drag = None;
            if self.tool != Tool::Select {
                return;
            }
            let offset = Point::new(
                (delta.x / self.zoom).round() as i32,
                (delta.y / self.zoom).round() as i32,
            )
            .snapped();
            if offset != Point::default() {
                let before = self.document.clone();
                for label in &mut self.document.labels {
                    if symbol.pins.iter().any(|pin| pin.id == label.id) {
                        label.at = label.at.offset(offset);
                    }
                }
                self.commit_schematic_page(before, None, Some((page, offset)));
            }
        }
    }
}

/// Where a sheet symbol's name is drawn: the bottom-left corner of the text,
/// just above the sheet's top-left corner.
fn sheet_name_anchor(sheet: Rect) -> egui::Pos2 {
    sheet.left_top() - Vec2::new(0., 2.)
}

