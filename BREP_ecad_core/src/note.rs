//! Notes on a schematic page: text, lines and images drawn on the sheet for a
//! reader. A note is drawing only: it joins no net, takes no part in the
//! electrical rule check, and never reaches the netlist or the board.
//!
//! A document holding a note is at [`NOTES_DOCUMENT_VERSION`], so an earlier
//! build refuses it instead of opening the sheet without its notes. Every
//! document without one is written as it was.

use serde::{Deserialize, Serialize};
use uuid::Uuid;

use crate::Point;

mod image;
pub use image::{ImageData, ImageNote, IMAGES_DOCUMENT_VERSION};

/// Format version of any document holding a note: newer than every other.
pub const NOTES_DOCUMENT_VERSION: u32 = 12;

/// One note on a schematic page.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case", deny_unknown_fields)]
pub enum Note {
    Text(TextNote),
    Line(LineNote),
    Image(ImageNote),
}

/// Free text on the sheet.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct TextNote {
    pub id: Uuid,
    /// The anchor the justification is measured from, in micrometres.
    pub at: Point,
    /// May hold line breaks.
    pub text: String,
    /// Character height and width, in micrometres.
    pub height: i32,
    pub width: i32,
    /// 0 reads left to right, 90 bottom to top. Sheet text is kept upright,
    /// as KiCad keeps it: KiCad 9 and 10 draw a text turned 180 degrees as one
    /// at 0, and one at 270 as one at 90.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub angle: i32,
    #[serde(default, skip_serializing_if = "is_default")]
    pub horizontal: Horizontal,
    #[serde(default, skip_serializing_if = "is_default")]
    pub vertical: Vertical,
    #[serde(default, skip_serializing_if = "crate::is_false")]
    pub bold: bool,
    #[serde(default, skip_serializing_if = "crate::is_false")]
    pub italic: bool,
    /// Absent: the sheet's own text colour.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub colour: Option<Colour>,
}

/// A line through two or more points on the sheet.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct LineNote {
    pub id: Uuid,
    pub points: Vec<Point>,
    /// Stroke width in micrometres; 0 is the sheet's default line width.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub width: i32,
    #[serde(default, skip_serializing_if = "is_default")]
    pub style: LineStyle,
    /// Absent: the sheet's own line colour.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub colour: Option<Colour>,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Horizontal {
    Left,
    #[default]
    Center,
    Right,
}

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Vertical {
    Top,
    #[default]
    Center,
    Bottom,
}

/// How a line is drawn. `Default` is the sheet's own line style, kept apart
/// from an explicit `Solid` so a line reads back as it was written.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum LineStyle {
    #[default]
    Default,
    Solid,
    Dash,
    Dot,
    DashDot,
    DashDotDot,
}

/// A colour with its opacity in thousandths (1000 is opaque).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct Colour {
    pub red: u8,
    pub green: u8,
    pub blue: u8,
    pub alpha: u16,
}

fn is_zero(value: &i32) -> bool {
    *value == 0
}

fn is_default<T: Default + PartialEq>(value: &T) -> bool {
    *value == T::default()
}

impl Note {
    pub fn id(&self) -> Uuid {
        match self {
            Note::Text(text) => text.id,
            Note::Line(line) => line.id,
            Note::Image(image) => image.id,
        }
    }

    /// A text's anchor, a line's points, or the corners of an image's bounds.
    pub fn points(&self) -> Vec<Point> {
        match self {
            Note::Text(text) => vec![text.at],
            Note::Line(line) => line.points.clone(),
            Note::Image(image) => {
                let Some([width, height]) = image.size_um() else {
                    return vec![image.at];
                };
                let x = (width / 2.).ceil() as i32;
                let y = (height / 2.).ceil() as i32;
                vec![
                    Point::new(image.at.x.saturating_sub(x), image.at.y.saturating_sub(y)),
                    Point::new(image.at.x.saturating_add(x), image.at.y.saturating_add(y)),
                ]
            }
        }
    }

    /// Move the note by `by`.
    pub fn offset(&mut self, by: Point) {
        match self {
            Note::Text(text) => text.at = text.at.offset(by),
            Note::Line(line) => line.points.iter_mut().for_each(|p| *p = p.offset(by)),
            Note::Image(image) => image.at = image.at.offset(by),
        }
    }

    /// Why the note cannot be stored, if it cannot.
    pub(crate) fn check(&self, valid_point: impl Fn(Point) -> bool) -> Result<(), String> {
        if !self.points().into_iter().all(valid_point) {
            return Err("A note lies outside the sheet".into());
        }
        match self {
            Note::Text(text) => {
                if text.text.trim().is_empty() {
                    return Err("A text note needs some text".into());
                }
                if !(1..=100_000).contains(&text.height) || !(1..=100_000).contains(&text.width) {
                    return Err("A text note's characters must be from 0.001 mm to 100 mm".into());
                }
                if ![0, 90].contains(&text.angle) {
                    return Err("A text note reads across (0 degrees) or upward (90 degrees)".into());
                }
            }
            Note::Line(line) => {
                if line.points.len() < 2 {
                    return Err("A line note needs two points or more".into());
                }
                if !(0..=10_000).contains(&line.width) {
                    return Err("A line note's width must be from 0 to 10 mm".into());
                }
            }
            Note::Image(image) => image.check()?,
        }
        if let Note::Text(TextNote { colour: Some(c), .. }) | Note::Line(LineNote { colour: Some(c), .. }) = self
            && c.alpha > 1000
        {
            return Err("A note colour's opacity is at most 1000 thousandths".into());
        }
        Ok(())
    }
}
