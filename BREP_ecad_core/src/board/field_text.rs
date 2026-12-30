//! A placed part's reference designator and value on the board: where each
//! is printed, turned, on which layer, how large, and whether it is shown, as
//! KiCad 9 and 10 keep a footprint's Reference and Value fields.
use super::Placement;
use crate::Point;
use crate::fabrication::{SILK_WIDTH, TEXT_HEIGHT};
use crate::graphic::{GraphicLayer, TEXT_HEIGHTS, normal_angle, turn_about};
use serde::{Deserialize, Serialize};
use std::collections::BTreeSet;

/// Documents in which a placement keeps its own reference text are this
/// version.
pub const REFERENCE_TEXT_DOCUMENT_VERSION: u32 = 27;
/// Documents in which a placement keeps its own value text are this version.
pub const VALUE_TEXT_DOCUMENT_VERSION: u32 = 28;
/// Documents in which a text is justified to its top or bottom are this
/// version.
pub const VERTICAL_JUSTIFY_DOCUMENT_VERSION: u32 = 31;

/// Which of a placed part's fields a text prints.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Hash)]
pub enum Field {
    Reference,
    Value,
}

/// How the text lies along its line from its point.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Justify {
    /// Starting at the point.
    Left,
    /// Centred on the point.
    #[default]
    Centre,
    /// Ending at the point.
    Right,
}

/// Where the text's line lies across from its point, as KiCad 9 and 10 plot
/// it: whatever the letters, descenders included.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Vertical {
    /// The capitals' tops a little below the point (0.045 of the height).
    Top,
    /// The capitals centred on the point.
    #[default]
    Centre,
    /// The line a little above the point (an eighth of the height).
    Bottom,
}

impl Vertical {
    /// The baseline's distance below the point, for letters `height` tall,
    /// on the board's Y-down drawing of a text that reads upright.
    fn baseline(self, height: i32) -> i32 {
        match self {
            Vertical::Top => height + height * 45 / 1000,
            Vertical::Centre => height / 2,
            Vertical::Bottom => -(height / 8),
        }
    }
}

/// A placement's reference designator or value as printed, in its
/// footprint's frame.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct FieldText {
    /// The text's point, in footprint coordinates: the centre of its height
    /// unless `vertical` says otherwise; along the line, see `justify`.
    pub at: Point,
    /// Counter-clockwise as seen on the footprint, whole degrees 0 to 359.
    pub angle: i32,
    /// A silkscreen or fabrication layer, as the footprint's drawn items name
    /// it: front is the side the part is on.
    pub layer: GraphicLayer,
    /// Height of the letters.
    pub height: i32,
    /// The pen.
    pub width: i32,
    #[serde(default, skip_serializing_if = "is_centre")]
    pub justify: Justify,
    #[serde(default, skip_serializing_if = "is_middle")]
    pub vertical: Vertical,
    /// Not printed or drawn; still the part's reference.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub hidden: bool,
    /// Drawn at its angle even when that reads upside down. Otherwise, as
    /// KiCad draws it, text turned past 90 and up to 270 degrees on the board
    /// is drawn half a turn back, on the same point and justified the same.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub unlocked: bool,
    /// Written right to left as seen from the part's own side, which KiCad's
    /// `mirror` says of its own accord: a part on the back has its text
    /// mirrored on the board unless this is set.
    #[serde(default, skip_serializing_if = "std::ops::Not::not")]
    pub mirrored: bool,
}

fn is_centre(justify: &Justify) -> bool {
    *justify == Justify::Centre
}

fn is_middle(vertical: &Vertical) -> bool {
    *vertical == Vertical::Centre
}

impl FieldText {
    /// Why the text cannot be kept, if it cannot.
    pub fn problem(&self) -> Option<&'static str> {
        if !matches!(self.layer, GraphicLayer::FrontSilk | GraphicLayer::BackSilk | GraphicLayer::FrontFab | GraphicLayer::BackFab) {
            return Some("is on a layer other than a silkscreen or fabrication drawing");
        }
        self.size_problem()
    }
    /// Why the text's size, turn or point cannot be kept, if they cannot,
    /// whatever its layer.
    pub(crate) fn size_problem(&self) -> Option<&'static str> {
        if !TEXT_HEIGHTS.contains(&self.height) {
            return Some("needs a text height between 0.1 and 100 mm");
        }
        if !(1..=self.height).contains(&self.width) {
            return Some("needs a pen between 0.001 mm and the text height");
        }
        if !(0..360).contains(&self.angle) {
            return Some("needs a text angle from 0 to 359 degrees");
        }
        if self.at.x.abs_diff(0) > 100_000_000 || self.at.y.abs_diff(0) > 100_000_000 {
            return Some("is outside the drawing area");
        }
        None
    }
}

/// Where a reference is drawn on the board: the text before it is turned,
/// and the turn.
struct Layout {
    layer: GraphicLayer,
    centre: Point,
    /// Counter-clockwise on the board, as drawn: after keeping it upright.
    angle: i32,
    mirrored: bool,
    /// The middle of the text's baseline, the font's anchor, unturned.
    anchor: Point,
    /// Half the length of the text along its line.
    half: i32,
}

impl Placement {
    /// The footprint point `transform` takes to board point `p`.
    pub(crate) fn untransform(&self, p: Point) -> Point {
        let p = Point::new(p.x - self.at.x, p.y - self.at.y).rotate((4 - self.rotation % 4) % 4);
        if self.bottom { Point::new(-p.x, p.y) } else { p }
    }
    /// The angle text turned `angle` on the footprint is turned on the board,
    /// counter-clockwise as seen from the front, 0 to 359: the footprint's
    /// turn, the text's own reversed on a part on the back, which is mirrored.
    pub(crate) fn board_angle(&self, angle: i32) -> i32 {
        let turn = -90 * i64::from(self.rotation);
        normal_angle(if self.bottom { turn - i64::from(angle) } else { turn + i64::from(angle) })
    }
    /// The reference text: the placement's own, or the spot BREP has always
    /// printed it on, 1 mm letters centred above the courtyard, upright on
    /// the board, on the part's own side's silkscreen.
    pub fn reference_text(&self) -> FieldText {
        self.reference_text.unwrap_or_else(|| {
            let (min, max) = self.courtyard();
            let centre = Point::new(
                ((i64::from(min.x) + i64::from(max.x)) / 2) as i32,
                min.y - SILK_WIDTH - TEXT_HEIGHT / 2,
            );
            let turn = 90 * i64::from(self.rotation);
            FieldText {
                at: self.untransform(centre),
                angle: normal_angle(if self.bottom { -turn } else { turn }),
                layer: GraphicLayer::FrontSilk,
                height: TEXT_HEIGHT,
                width: SILK_WIDTH,
                justify: Justify::Centre,
                vertical: Vertical::Centre,
                hidden: false,
                unlocked: false,
                mirrored: false,
            }
        })
    }
    /// The value text: the placement's own, or where BREP has always written
    /// it to KiCad, hidden: 2 mm below the part's origin on its side's
    /// fabrication drawing, 1 mm letters, upright on the board.
    pub fn value_text_or_default(&self) -> FieldText {
        self.value_text.unwrap_or_else(|| {
            let turn = -90 * i64::from(self.rotation);
            FieldText {
                at: Point::new(0, 2000),
                angle: normal_angle(if self.bottom { turn } else { -turn }),
                layer: GraphicLayer::FrontFab,
                height: 1000,
                width: 150,
                justify: Justify::Centre,
                vertical: Vertical::Centre,
                hidden: true,
                unlocked: false,
                mirrored: false,
            }
        })
    }
    /// The text of `field`, the placement's own or BREP's default.
    pub fn field_text(&self, field: Field) -> FieldText {
        match field {
            Field::Reference => self.reference_text(),
            Field::Value => self.value_text_or_default(),
        }
    }
    /// Gives `field` the text `text`, as the placement's own.
    pub fn set_field_text(&mut self, field: Field, text: FieldText) {
        match field {
            Field::Reference => self.reference_text = Some(text),
            Field::Value => self.value_text = Some(text),
        }
    }
    /// The text of `field` moved so it is drawn centred on board point `to`.
    pub fn field_moved_to(&self, field: Field, to: Point) -> FieldText {
        FieldText { at: self.untransform(to), ..self.field_text(field) }
    }
    /// The board point the text of `field` is drawn about: its point.
    pub fn field_centre(&self, field: Field) -> Point {
        self.transform(self.field_text(field).at)
    }
    /// The angle of the text of `field` on the board, counter-clockwise as
    /// seen from the front, before KiCad's keep-upright.
    pub fn field_board_angle(&self, field: Field) -> i32 {
        self.board_angle(self.field_text(field).angle)
    }
    /// The text of `field` turned to `angle` on the board, counter-clockwise
    /// as seen from the front.
    pub fn field_at_board_angle(&self, field: Field, angle: i32) -> FieldText {
        let turn = -90 * i64::from(self.rotation);
        let angle = i64::from(angle);
        FieldText {
            angle: normal_angle(if self.bottom { turn - angle } else { angle - turn }),
            ..self.field_text(field)
        }
    }
    fn field_layout(&self, reference: FieldText, text: &str) -> Option<Layout> {
        if reference.hidden {
            return None;
        }
        let layer = if self.bottom { reference.layer.flipped() } else { reference.layer };
        let centre = self.transform(reference.at);
        let mut angle = self.board_angle(reference.angle);
        if !reference.unlocked && angle > 90 && angle <= 270 {
            angle -= 180;
        }
        // The font puts the middle of the text's baseline on its anchor; the
        // anchor is moved along the line for a justified text, the way the
        // letters run (right to left when mirrored, as text on a part on the
        // back is, to read from the back).
        let mirrored = reference.mirrored != self.bottom;
        let unit = reference.height / 6;
        let count = text.chars().count().min(i32::MAX as usize / 5) as i32;
        let half = (count * 5 - 1).max(0) * unit / 2;
        let along = match reference.justify {
            Justify::Left => half,
            Justify::Centre => 0,
            Justify::Right => -half,
        };
        let along = if mirrored { -along } else { along };
        let anchor = Point::new(centre.x + along, centre.y + reference.vertical.baseline(reference.height));
        Some(Layout { layer, centre, angle, mirrored, anchor, half })
    }
    /// The board layer the reference `text` is drawn on, its pen and centre
    /// lines in board coordinates, as KiCad draws it; nothing when hidden.
    pub fn reference_ink(&self, text: &str, unsupported: &mut BTreeSet<char>) -> Option<(GraphicLayer, i32, Vec<Vec<Point>>)> {
        self.field_ink(self.reference_text(), text, unsupported)
    }
    /// The value `text` as [`Placement::reference_ink`] draws the reference:
    /// nothing when the placement keeps no value text of its own, whose
    /// value BREP has always kept hidden.
    pub fn value_ink(&self, text: &str, unsupported: &mut BTreeSet<char>) -> Option<(GraphicLayer, i32, Vec<Vec<Point>>)> {
        self.field_ink(self.value_text?, text, unsupported)
    }
    /// `text` printed as `field` says, on this placement.
    pub fn field_ink(&self, reference: FieldText, text: &str, unsupported: &mut BTreeSet<char>) -> Option<(GraphicLayer, i32, Vec<Vec<Point>>)> {
        let layout = self.field_layout(reference, text)?;
        let mut strokes = crate::font::text_strokes(text, layout.anchor, reference.height, layout.mirrored, unsupported);
        if layout.angle != 0 {
            for p in strokes.iter_mut().flatten() {
                *p = turn_about(*p, layout.centre, layout.angle);
            }
        }
        Some((layout.layer, reference.width, strokes))
    }
    /// The board layer the reference `text` is drawn on and the corners of
    /// the box it is drawn in, pen included, turned as it is drawn; nothing
    /// when hidden.
    pub fn reference_box(&self, text: &str) -> Option<(GraphicLayer, [Point; 4])> {
        self.field_box(self.reference_text(), text)
    }
    /// The box `text` printed as `field` says is drawn in, as
    /// [`Placement::reference_box`] gives the reference's: down to its
    /// descenders when a letter has one.
    pub fn field_box(&self, reference: FieldText, text: &str) -> Option<(GraphicLayer, [Point; 4])> {
        let layout = self.field_layout(reference, text)?;
        let pen = reference.width / 2;
        let below = if crate::font::descends(text) { reference.height / 6 * 2 } else { 0 };
        let (x0, x1) = (layout.anchor.x - layout.half - pen, layout.anchor.x + layout.half + pen);
        // Capitals rise a height above the line; for a centred text this is
        // the point less half the height, rounded as the line is.
        let (y0, y1) = (layout.anchor.y - reference.height / 2 * 2 - pen, layout.anchor.y + below + pen);
        let corners = [Point::new(x0, y0), Point::new(x1, y0), Point::new(x1, y1), Point::new(x0, y1)];
        Some((layout.layer, corners.map(|p| turn_about(p, layout.centre, layout.angle))))
    }
}
