//! Notes on the sheet in the editor: the Text and Line tools, picking, moving,
//! turning and the Inspector rows of a text, a line or an image.
//!
//! A note is drawing only (see [`brep_ecad_core::note`]): nothing here touches a
//! net. Nothing a note cannot hold is stored: an empty text, a size out of range
//! or a line of one point is refused before the edit, and a text turned past
//! upward folds back upright, as KiCad keeps sheet text and as import maps it.
//! A note is moved by whole grid steps from where it was, never snapped, so a
//! note read off the grid keeps its place against its neighbours.
use brep_ecad_core::note::{Horizontal, LineNote, LineStyle, Note, TextNote, Vertical};
use brep_ecad_core::{Document, Point};
use egui::{Align2, Color32, FontId, Pos2, Rect, Stroke, Vec2};
use brep_ecad_core::Uuid;

use crate::{ACCENT, Editor, Selection, Spin, Tool, job_align};

/// A new text note's character height and width: KiCad's own default, 1.27 mm.
pub(crate) const DEFAULT_TEXT_HEIGHT: i32 = 1270;

/// A text note laid out as the sheet draws it: its height on screen, never
/// smaller than can be read, italic as set, and its rows justified.
pub(crate) fn text_galley(ctx: &egui::Context, text: &TextNote, zoom: f32, ink: Color32) -> std::sync::Arc<egui::Galley> {
    let halign = match text.horizontal {
        Horizontal::Left => egui::Align::LEFT,
        Horizontal::Center => egui::Align::Center,
        Horizontal::Right => egui::Align::RIGHT,
    };
    let mut job = egui::text::LayoutJob::default();
    let font = FontId::proportional((text.height as f32 * zoom).clamp(6., 96.));
    let mut format = egui::TextFormat::simple(font, ink);
    format.italics = text.italic;
    job.append(&text.text, 0., format);
    job.halign = halign;
    ctx.fonts_mut(|fonts| fonts.layout_job(job))
}

/// Where a text note's box sits about its anchor, unturned.
pub(crate) fn text_align(text: &TextNote) -> Align2 {
    Align2([
        job_align(text.horizontal == Horizontal::Left, text.horizontal == Horizontal::Right),
        job_align(text.vertical == Vertical::Top, text.vertical == Vertical::Bottom),
    ])
}

/// The screen box a text note covers when drawn at `anchor`, turned as it reads.
fn text_bounds(ctx: &egui::Context, text: &TextNote, anchor: Pos2, zoom: f32) -> Rect {
    let galley = text_galley(ctx, text, zoom, Color32::WHITE);
    let unturned = text_align(text).anchor_size(anchor, galley.size());
    if text.angle != 90 {
        return unturned;
    }
    // Upward text turns a quarter anticlockwise about its anchor, as
    // `turned_text` draws it (egui's angles run clockwise).
    let turn = egui::emath::Rot2::from_angle(-std::f32::consts::FRAC_PI_2);
    let corners = [unturned.left_top(), unturned.right_top(), unturned.left_bottom(), unturned.right_bottom()];
    Rect::from_points(&corners.map(|c| anchor + turn * (c - anchor)))
}

/// The distance from `p` to the segment `a`–`b`.
fn segment_distance(p: Pos2, a: Pos2, b: Pos2) -> f32 {
    let ab = b - a;
    let t = if ab.length_sq() > 0. { ((p - a).dot(ab) / ab.length_sq()).clamp(0., 1.) } else { 0. };
    p.distance(a + ab * t)
}

/// Apply a group's motion to one note: `map` moves its points; a quarter turn
/// turns a text between across and upward (a text turned past upward reads
/// across again, KiCad's upright rule), and a mirror reflects its justification
/// along the line it reads, so the text stays on the side it was. An image has
/// no turn of its own: only its centre moves.
pub(crate) fn transform(note: &mut Note, map: &impl Fn(Point) -> Point, spin: Spin) {
    match note {
        Note::Text(text) => {
            text.at = map(text.at);
            match spin {
                Spin::Turn(turn) if turn % 2 == 1 => text.angle = 90 - text.angle,
                Spin::Turn(_) => {}
                Spin::Mirror if text.angle == 90 => text.vertical = flip_vertical(text.vertical),
                Spin::Mirror => text.horizontal = flip_horizontal(text.horizontal),
            }
        }
        Note::Line(line) => line.points.iter_mut().for_each(|p| *p = map(*p)),
        Note::Image(image) => image.at = map(image.at),
    }
}

fn flip_horizontal(h: Horizontal) -> Horizontal {
    match h {
        Horizontal::Left => Horizontal::Right,
        Horizontal::Right => Horizontal::Left,
        Horizontal::Center => Horizontal::Center,
    }
}

fn flip_vertical(v: Vertical) -> Vertical {
    match v {
        Vertical::Top => Vertical::Bottom,
        Vertical::Bottom => Vertical::Top,
        Vertical::Center => Vertical::Center,
    }
}

/// The choices of a text note's angle, justification and a line's style, for
/// the Inspector's dropdowns: `(value, hit id, label)`.
const ANGLES: [(i32, &str, &str); 2] = [(0, "0", "Across (0°)"), (90, "90", "Upward (90°)")];
const HORIZONTAL: [(Horizontal, &str, &str); 3] = [
    (Horizontal::Left, "left", "Left"),
    (Horizontal::Center, "center", "Centre"),
    (Horizontal::Right, "right", "Right"),
];
const VERTICAL: [(Vertical, &str, &str); 3] = [
    (Vertical::Top, "top", "Top"),
    (Vertical::Center, "center", "Centre"),
    (Vertical::Bottom, "bottom", "Bottom"),
];
const STYLES: [(LineStyle, &str, &str); 6] = [
    (LineStyle::Default, "default", "Sheet default"),
    (LineStyle::Solid, "solid", "Solid"),
    (LineStyle::Dash, "dash", "Dash"),
    (LineStyle::Dot, "dot", "Dot"),
    (LineStyle::DashDot, "dash_dot", "Dash-dot"),
    (LineStyle::DashDotDot, "dash_dot_dot", "Dash-dot-dot"),
];

/// A size field in millimetres over a value kept in micrometres: the value is
/// written only when the field changed and rounds to a different number, so a
/// note that is only looked at is never rewritten.
fn micrometres(ui: &mut egui::Ui, value: i32, range: std::ops::RangeInclusive<f64>) -> (Option<i32>, egui::Response) {
    let mut mm = f64::from(value) / 1000.;
    let response = ui.add(egui::DragValue::new(&mut mm).speed(0.05).range(range).max_decimals(3).suffix(" mm"));
    let changed = (response.changed() && (mm * 1000.).round() as i32 != value).then(|| (mm * 1000.).round() as i32);
    (changed, response)
}

impl Editor {
    /// The tool card of the Text tool: what the next note says and its size.
    pub(crate) fn text_tool_card(&mut self, ui: &mut egui::Ui) {
        ui.label("Text:");
        let field = ui.add(egui::TextEdit::singleline(&mut self.text_note_text).desired_width(160.));
        self.properties_hits.mark("tool:text_note_text", &field);
        ui.label("Size:");
        let (changed, size) = micrometres(ui, self.text_note_height, 0.001..=100.);
        self.properties_hits.mark("tool:text_note_height", &size);
        if let Some(height) = changed {
            self.text_note_height = height;
        }
        ui.label("Click the sheet to place it. A note is drawing only: it joins no net.");
    }

    /// The tool card of the Line tool.
    pub(crate) fn line_tool_card(&mut self, ui: &mut egui::Ui) {
        ui.label(match self.line_points.len() {
            0 => "Click the first point of the line.".to_owned(),
            1 => "Click the next point.".to_owned(),
            n => format!(
                "{n} points. Click the next, or click the last again or press Enter to finish; Escape drops the line."
            ),
        });
    }

    /// How many points the line under way has, for a host's tool card.
    pub fn line_point_count(&self) -> usize {
        self.line_points.len()
    }

    /// Whether the line under way has the two points a line needs.
    pub(crate) fn line_can_finish(&self) -> bool {
        self.line_points.len() >= 2
    }

    /// The Text tool's click: a text note at `at`, selected, as one undo step.
    pub(crate) fn place_text_note(&mut self, at: Point) {
        let text = self.text_note_text.trim_end().to_owned();
        if text.trim().is_empty() {
            self.notice = Some("Type the note's text first.".into());
            return;
        }
        let note = Note::Text(TextNote {
            id: Uuid::new_v4(),
            at,
            text,
            height: self.text_note_height,
            width: self.text_note_height,
            angle: 0,
            horizontal: Horizontal::Left,
            vertical: Vertical::Bottom,
            bold: false,
            italic: false,
            colour: None,
        });
        self.add_note(note);
        self.text_note_placed = true;
    }

    /// Whether the Text tool placed a note since the last call. The click took
    /// the keyboard from the host's field, and the new note is selected with
    /// the tool still up, so the next words typed would run as the sheet's
    /// shortcuts (R turning the note, Backspace deleting it), as the Net label
    /// audit found for labels. The host answers by focusing its field again
    /// with the words selected: typing replaces them, another click repeats them.
    pub fn take_text_note_placed(&mut self) -> bool {
        std::mem::take(&mut self.text_note_placed)
    }

    /// The Line tool's click: the next point, or the end of the line on a click
    /// on its last point.
    pub(crate) fn add_line_point(&mut self, q: Point) {
        if self.line_points.last() == Some(&q) {
            return self.finish_line();
        }
        self.line_points.push(q);
    }

    /// Put the line drawn so far on the sheet, as one undo step.
    pub(crate) fn finish_line(&mut self) {
        if self.line_points.len() < 2 {
            self.notice = Some("A line needs two points: click another point.".into());
            return;
        }
        let points = std::mem::take(&mut self.line_points);
        self.add_note(Note::Line(LineNote { id: Uuid::new_v4(), points, width: 0, style: LineStyle::Default, colour: None }));
    }

    /// Add `note` to the page and select it, refused by name when the page
    /// cannot hold it.
    fn add_note(&mut self, note: Note) {
        let id = note.id();
        let added = self.transaction(|d| {
            d.notes.push(note);
            d.refresh_version();
        });
        if added && self.document.notes.iter().any(|n| n.id() == id) {
            self.select_only(Some(Selection::Note(id)));
        }
    }

    /// Ctrl+D on a note: a copy one grid step down and right, selected.
    pub(crate) fn duplicate_note(&mut self, id: Uuid) {
        let Some(mut copy) = self.document.notes.iter().find(|n| n.id() == id).cloned() else {
            return;
        };
        let new = Uuid::new_v4();
        match &mut copy {
            Note::Text(text) => text.id = new,
            Note::Line(line) => line.id = new,
            Note::Image(image) => image.id = new,
        }
        copy.offset(Point::new(1270, 1270));
        self.add_note(copy);
    }

    /// The Move tool's click on a note: its first point to `q`, the rest with it.
    pub(crate) fn move_note_to(&mut self, id: Uuid, q: Point) {
        self.transaction(|d| {
            if let Some(note) = d.notes.iter_mut().find(|n| n.id() == id)
                && let Some(first) = note.points().first().copied()
            {
                note.offset(Point::new(q.x - first.x, q.y - first.y));
            }
        });
    }

    /// Whether the one selected item is a note that turns: a text or a line.
    pub(crate) fn note_turns(&self) -> bool {
        let Some(Selection::Note(id)) = self.selected else { return false };
        self.document.notes.iter().any(|n| n.id() == id && !matches!(n, Note::Image(_)))
    }

    /// R or X on one note. A text turns or mirrors about its own anchor, which
    /// stays where it is; a line about the grid point nearest its middle, as a
    /// group does. An image has no turn.
    pub(crate) fn turn_note(&mut self, id: Uuid, spin: Spin) {
        let Some(note) = self.document.notes.iter().find(|n| n.id() == id) else { return };
        let points = note.points();
        let about = match note {
            Note::Image(_) => return,
            Note::Text(text) => text.at,
            Note::Line(_) => {
                let (Some(x0), Some(x1), Some(y0), Some(y1)) = (
                    points.iter().map(|p| p.x).min(),
                    points.iter().map(|p| p.x).max(),
                    points.iter().map(|p| p.y).min(),
                    points.iter().map(|p| p.y).max(),
                ) else {
                    return;
                };
                Point::new(((i64::from(x0) + i64::from(x1)) / 2) as i32, ((i64::from(y0) + i64::from(y1)) / 2) as i32)
                    .snapped()
            }
        };
        let map = |p: Point| match spin {
            Spin::Turn(turn) => Point::new(p.x - about.x, p.y - about.y).rotate(turn).offset(about),
            Spin::Mirror => Point::new(2 * about.x - p.x, p.y),
        };
        self.transaction(|d| {
            if let Some(note) = d.notes.iter_mut().find(|n| n.id() == id) {
                transform(note, &map, spin);
            }
        });
    }

    /// The note under `p`, topmost first: a text by the box it is drawn in, a
    /// line by its segments, an image by its bounds.
    pub(crate) fn hit_note(&self, p: Pos2, rect: Rect, ctx: &egui::Context) -> Option<Selection> {
        // In drawing order, topmost first: images are drawn under the text
        // and lines, so a text over an image is picked before it.
        let (images, drawn): (Vec<&Note>, Vec<&Note>) =
            self.document.notes.iter().partition(|note| matches!(note, Note::Image(_)));
        drawn.into_iter().rev().chain(images.into_iter().rev()).find_map(|note| {
            let hit = match note {
                Note::Text(text) => text_bounds(ctx, text, self.screen(text.at, rect), self.zoom).expand(3.).contains(p),
                Note::Line(line) => {
                    let reach = (line.width as f32 * self.zoom / 2.).max(0.) + 5.;
                    line.points
                        .windows(2)
                        .any(|s| segment_distance(p, self.screen(s[0], rect), self.screen(s[1], rect)) <= reach)
                }
                Note::Image(image) => image.size_um().is_some_and(|[width, height]| {
                    let size = Vec2::new(width as f32, height as f32) * self.zoom;
                    Rect::from_center_size(self.screen(image.at, rect), size).contains(p)
                }),
            };
            hit.then(|| Selection::Note(note.id()))
        })
    }

    /// `note:<index>`, in the page's note order, for a host that drives the
    /// editor by key: a point the editor picks the note at (a text's anchor,
    /// the middle of a line's longest segment, an image's centre).
    pub(crate) fn note_hits(&self, document: &Document, canvas: Rect) -> Vec<(String, Rect)> {
        let mut out = vec![];
        for (i, note) in document.notes.iter().enumerate() {
            let at = match note {
                Note::Text(text) => self.screen(text.at, canvas),
                Note::Image(image) => self.screen(image.at, canvas),
                Note::Line(line) => {
                    let Some((a, b)) = line
                        .points
                        .windows(2)
                        .map(|s| (self.screen(s[0], canvas), self.screen(s[1], canvas)))
                        .max_by(|a, b| a.0.distance(a.1).total_cmp(&b.0.distance(b.1)))
                    else {
                        continue;
                    };
                    a.lerp(b, 0.5)
                }
            };
            out.push((format!("note:{i}"), Rect::from_center_size(at, Vec2::splat(8.))));
        }
        out
    }

    /// The selected notes, outlined: a text's or an image's box, a line traced.
    pub(crate) fn paint_note_selection(&self, painter: &egui::Painter, rect: Rect, members: &[Selection]) {
        let stroke = Stroke::new(1.5, ACCENT);
        for note in &self.document.notes {
            if !members.contains(&Selection::Note(note.id())) {
                continue;
            }
            match note {
                Note::Text(text) => {
                    let bounds = text_bounds(painter.ctx(), text, self.screen(text.at, rect), self.zoom).expand(3.);
                    painter.rect_stroke(bounds, 2., stroke, egui::StrokeKind::Outside);
                    painter.circle_filled(self.screen(text.at, rect), 3., ACCENT);
                }
                Note::Line(line) => {
                    let points: Vec<Pos2> = line.points.iter().map(|p| self.screen(*p, rect)).collect();
                    painter.add(egui::Shape::line(points.clone(), Stroke::new(3., ACCENT.gamma_multiply(0.6))));
                    for p in points {
                        painter.circle_filled(p, 3., ACCENT);
                    }
                }
                Note::Image(image) => {
                    if let Some([width, height]) = image.size_um() {
                        let size = Vec2::new(width as f32, height as f32) * self.zoom;
                        let bounds = Rect::from_center_size(self.screen(image.at, rect), size);
                        painter.rect_stroke(bounds, 0., stroke, egui::StrokeKind::Outside);
                    }
                }
            }
        }
    }

    /// The Text tool's note where it would go, and the Line tool's line so far
    /// with its next segment to the pointer.
    pub(crate) fn paint_note_preview(&self, painter: &egui::Painter, rect: Rect, q: Point) {
        match self.tool {
            Tool::Text if !self.text_note_text.trim().is_empty() => {
                let ghost = TextNote {
                    id: Uuid::nil(),
                    at: q,
                    text: self.text_note_text.trim_end().to_owned(),
                    height: self.text_note_height,
                    width: self.text_note_height,
                    angle: 0,
                    horizontal: Horizontal::Left,
                    vertical: Vertical::Bottom,
                    bold: false,
                    italic: false,
                    colour: None,
                };
                let galley = text_galley(painter.ctx(), &ghost, self.zoom, ACCENT);
                crate::turned_text(painter, self.screen(q, rect), text_align(&ghost), galley, ACCENT, 0);
            }
            Tool::Line if !self.line_points.is_empty() => {
                let points: Vec<Pos2> =
                    self.line_points.iter().chain(std::iter::once(&q)).map(|p| self.screen(*p, rect)).collect();
                painter.add(egui::Shape::line(points, Stroke::new(1.5, ACCENT)));
            }
            _ => {}
        }
    }

    /// The Inspector's rows for the selected note. Each field is one undo step
    /// however long it is typed in or dragged, and writes only when it changed.
    pub(crate) fn note_inspector(&mut self, ui: &mut egui::Ui, id: Uuid) {
        let Some(note) = self.document.notes.iter().find(|n| n.id() == id).cloned() else { return };
        match note {
            Note::Text(text) => self.text_rows(ui, id, text),
            Note::Line(line) => self.line_rows(ui, id, line),
            Note::Image(image) => {
                ui.label(egui::RichText::new("Image").strong());
                if let Some([width, height]) = image.size_um() {
                    ui.label(format!("{:.2} × {:.2} mm at its own resolution", width / 1000., height / 1000.));
                }
                ui.small("Drag to move it. An image has no turn; Delete removes it.");
            }
        }
    }

    fn edit_note(&mut self, id: Uuid, field: &str, f: impl FnOnce(&mut Note)) {
        self.transaction_as(Some(format!("note:{id}:{field}")), |d| {
            if let Some(note) = d.notes.iter_mut().find(|n| n.id() == id) {
                f(note);
            }
        });
    }

    fn text_rows(&mut self, ui: &mut egui::Ui, id: Uuid, text: TextNote) {
        let edit_text = |editor: &mut Self, field: &str, f: Box<dyn FnOnce(&mut TextNote)>| {
            editor.edit_note(id, field, |note| {
                if let Note::Text(text) = note {
                    f(text)
                }
            })
        };
        ui.label(egui::RichText::new("Text note").strong());
        ui.label("Text");
        let mut words = text.text.clone();
        let field = ui.add(egui::TextEdit::multiline(&mut words).desired_rows(2).desired_width(f32::INFINITY));
        self.properties_hits.mark("note_text", &field);
        if field.changed() {
            if words.trim().is_empty() {
                self.notice = Some("A text note needs some text: delete the note to take it away.".into());
            } else {
                edit_text(self, "text", Box::new(move |t| t.text = words));
            }
        }
        egui::Grid::new("note-text-rows").num_columns(2).show(ui, |ui| {
            ui.label("Height");
            {
                let (changed, r) = micrometres(ui, text.height, 0.001..=100.);
                self.properties_hits.mark("note_height", &r);
                if let Some(height) = changed {
                    edit_text(self, "height", Box::new(move |t| t.height = height));
                }
            }
            ui.end_row();
            ui.label("Width");
            {
                let (changed, r) = micrometres(ui, text.width, 0.001..=100.);
                self.properties_hits.mark("note_width", &r);
                if let Some(width) = changed {
                    edit_text(self, "width", Box::new(move |t| t.width = width));
                }
            }
            ui.end_row();
            ui.label("Reads");
            let mut angle = text.angle;
            self.properties_hits.enum_dropdown(ui, "note_angle", &ANGLES, &mut angle);
            if angle != text.angle {
                edit_text(self, "angle", Box::new(move |t| t.angle = angle));
            }
            ui.end_row();
            ui.label("Across");
            let mut horizontal = text.horizontal;
            self.properties_hits.enum_dropdown(ui, "note_horizontal", &HORIZONTAL, &mut horizontal);
            if horizontal != text.horizontal {
                edit_text(self, "horizontal", Box::new(move |t| t.horizontal = horizontal));
            }
            ui.end_row();
            ui.label("Up and down");
            let mut vertical = text.vertical;
            self.properties_hits.enum_dropdown(ui, "note_vertical", &VERTICAL, &mut vertical);
            if vertical != text.vertical {
                edit_text(self, "vertical", Box::new(move |t| t.vertical = vertical));
            }
            ui.end_row();
        });
        let mut bold = text.bold;
        let b = ui.checkbox(&mut bold, "Bold");
        self.properties_hits.mark("note_bold", &b);
        if b.changed() {
            edit_text(self, "bold", Box::new(move |t| t.bold = bold));
        }
        let mut italic = text.italic;
        let i = ui.checkbox(&mut italic, "Italic");
        self.properties_hits.mark("note_italic", &i);
        if i.changed() {
            edit_text(self, "italic", Box::new(move |t| t.italic = italic));
        }
        self.colour_row(ui, id, text.colour);
        ui.small("Drag to move it. R turns it between across and upward; X mirrors its justification.");
    }

    fn line_rows(&mut self, ui: &mut egui::Ui, id: Uuid, line: LineNote) {
        let edit_line = |editor: &mut Self, field: &str, f: Box<dyn FnOnce(&mut LineNote)>| {
            editor.edit_note(id, field, |note| {
                if let Note::Line(line) = note {
                    f(line)
                }
            })
        };
        ui.label(egui::RichText::new("Line note").strong());
        ui.label(format!("{} points", line.points.len()));
        egui::Grid::new("note-line-rows").num_columns(2).show(ui, |ui| {
            ui.label("Width");
            {
                let (changed, r) = micrometres(ui, line.width, 0.0..=10.);
                self.properties_hits.mark("note_line_width", &r);
                if let Some(width) = changed {
                    edit_line(self, "width", Box::new(move |l| l.width = width));
                }
            }
            ui.end_row();
            ui.label("Style");
            let mut style = line.style;
            self.properties_hits.enum_dropdown(ui, "note_style", &STYLES, &mut style);
            if style != line.style {
                edit_line(self, "style", Box::new(move |l| l.style = style));
            }
            ui.end_row();
        });
        if line.width == 0 {
            ui.small("Width 0 is the sheet's own line width.");
        }
        self.colour_row(ui, id, line.colour);
        ui.small("Drag to move it. R turns it a quarter about its middle; X mirrors it.");
    }

    /// A note's own colour, shown, with a way back to the sheet's colour.
    fn colour_row(&mut self, ui: &mut egui::Ui, id: Uuid, colour: Option<brep_ecad_core::note::Colour>) {
        let Some(c) = colour else { return };
        ui.horizontal(|ui| {
            let (swatch, _) = ui.allocate_exact_size(Vec2::splat(14.), egui::Sense::hover());
            ui.painter().rect_filled(swatch, 2., Color32::from_rgba_unmultiplied(c.red, c.green, c.blue, (u32::from(c.alpha) * 255 / 1000) as u8));
            ui.label(format!("#{:02X}{:02X}{:02X}, {}% opaque", c.red, c.green, c.blue, c.alpha / 10));
        });
        let b = ui.button("Use the sheet's colour");
        self.properties_hits.mark("note_colour_clear", &b);
        if b.clicked() {
            self.edit_note(id, "colour", |note| match note {
                Note::Text(text) => text.colour = None,
                Note::Line(line) => line.colour = None,
                Note::Image(_) => {}
            });
        }
    }
}
