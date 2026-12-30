//! The legend's design rule checks, as KiCad 9 and 10 make them: silkscreen
//! ink past the board edge (or nearer it than the silk clearance), and
//! silkscreen ink over a pad, via or hole the solder mask leaves open on its
//! side. That is measured to the copper or hole itself, as KiCad 10 does, not
//! to the opening's edge: its mask margin is not counted. KiCad 9 counts it, so
//! it reports more round a positive margin and less within a negative one.
//! An opening drawn on the mask counts too, as drawn, except under silkscreen
//! lines and shapes the same part draws (KiCad 9 reports those as well).
//!
//! Ink is measured from its centre lines: a line's ink reaches half its pen
//! beyond them, a filled circle's its radius and half its pen. Ink that only
//! touches the edge or an opening is no finding.

use super::{Board, BoardEdgeGeometry, CopperRef, Shape, Violation, ViolationKind};
use crate::Point;
use crate::fabrication::{Opening, mask_openings};
use crate::graphic::GraphicLayer;
use std::collections::{BTreeMap, BTreeSet};
use uuid::Uuid;

/// One silk item's ink: its name in a finding, its side, its centre-line
/// shapes, the reach of its ink beyond them, and its filled outlines.
struct Ink {
    name: String,
    /// The part that draws it, when it is a line or shape and not a text.
    drawn_by: Option<Uuid>,
    top: bool,
    lines: Vec<Shape>,
    half: f64,
    regions: Vec<Shape>,
    /// Points of the centre lines, to tell an item wholly off the board.
    points: Vec<Point>,
}

impl Ink {
    fn new(name: String, layer: GraphicLayer, width: i32, filled: bool, strokes: &[Vec<Point>], disc: Option<(Point, i32)>) -> Ink {
        let top = layer == GraphicLayer::FrontSilk;
        if let Some((centre, radius)) = disc {
            let half = f64::from(radius) + f64::from(width) / 2.;
            return Ink { name, drawn_by: None, top, lines: vec![Shape::circle(centre, 0)], half, regions: vec![], points: vec![centre] };
        }
        let mut lines = vec![];
        let mut regions = vec![];
        for line in strokes {
            match line.as_slice() {
                [] => {}
                [p] => lines.push(Shape::circle(*p, 0)),
                _ => lines.extend(line.windows(2).map(|s| Shape::segment(s[0], s[1], 0))),
            }
            if filled && line.len() >= 4 {
                regions.push(Shape::polygon(line[..line.len() - 1].to_vec(), 0));
            }
        }
        let points = strokes.iter().flatten().copied().collect();
        Ink { name, drawn_by: None, top, lines, half: f64::from(width) / 2., regions, points }
    }

    /// The ink's bounds, its reach included.
    fn bounds(&self) -> (Point, Point) {
        let reach = self.half.ceil() as i32;
        let (mut lo, mut hi) = (Point::new(i32::MAX, i32::MAX), Point::new(i32::MIN, i32::MIN));
        for p in &self.points {
            lo = Point::new(lo.x.min(p.x - reach), lo.y.min(p.y - reach));
            hi = Point::new(hi.x.max(p.x + reach), hi.y.max(p.y + reach));
        }
        (lo, hi)
    }

    /// Whether the ink covers part of `shape` (its interior, not its edge).
    fn covers(&self, shape: &Shape) -> bool {
        self.lines.iter().any(|line| {
            let d = line.distance(shape);
            d == 0. || d < self.half
        }) || self.regions.iter().any(|region| region.distance(shape) == 0.)
    }
}

fn overlaps((a0, a1): (Point, Point), (b0, b1): (Point, Point)) -> bool {
    a0.x <= b1.x && b0.x <= a1.x && a0.y <= b1.y && b0.y <= a1.y
}

impl Board {
    /// Every silk item on the board: what is drawn on the board itself, each
    /// part's own drawing, and the references, values, footprint texts and
    /// other fields the parts show.
    fn legend_inks(&self, references: &BTreeMap<Uuid, String>, values: &BTreeMap<Uuid, String>) -> Vec<Ink> {
        let mut inks = vec![];
        let mut unsupported = BTreeSet::new();
        for layer in [GraphicLayer::FrontSilk, GraphicLayer::BackSilk] {
            for d in self.drawing_on(layer) {
                inks.push(Ink::new(format!("board silkscreen on {}", layer.name()), layer, d.width, d.filled, &d.strokes, d.disc));
            }
            for placement in &self.placements {
                let reference = references.get(&placement.component).map_or("?", String::as_str);
                for d in placement.drawing_on(layer) {
                    let ink = Ink::new(format!("{reference} silkscreen on {}", layer.name()), layer, d.width, d.filled, &d.strokes, d.disc);
                    inks.push(Ink { drawn_by: Some(placement.component), ..ink });
                }
            }
        }
        for placement in &self.placements {
            let reference = references.get(&placement.component).map_or("?", String::as_str);
            let value = values.get(&placement.component).map_or("", String::as_str);
            let fields = [
                ("reference".to_owned(), placement.reference_ink(reference, &mut unsupported)),
                ("value".to_owned(), placement.value_ink(value, &mut unsupported)),
            ];
            let texts = placement.text_inks(reference, value, &mut unsupported);
            let texts = texts.into_iter().map(|(name, layer, width, strokes)| (name, Some((layer, width, strokes))));
            for (field, ink) in fields.into_iter().chain(texts) {
                if let Some((layer, width, strokes)) = ink
                    && matches!(layer, GraphicLayer::FrontSilk | GraphicLayer::BackSilk)
                {
                    inks.push(Ink::new(format!("{reference} {field} on {}", layer.name()), layer, width, false, &strokes, None));
                }
            }
        }
        inks
    }

    /// The legend's findings: [`ViolationKind::SilkEdge`] and
    /// [`ViolationKind::SilkOverOpening`].
    pub(super) fn legend_findings(
        &self,
        boundary: &impl BoardEdgeGeometry,
        references: &BTreeMap<Uuid, String>,
        values: &BTreeMap<Uuid, String>,
        violations: &mut Vec<Violation>,
    ) {
        let inks = self.legend_inks(references, values);
        let clearance = f64::from(self.rules.silk_clearance);
        for ink in &inks {
            let Some((nearest, gap)) = ink
                .lines
                .iter()
                .map(|line| (line, boundary.copper_gap(line)))
                .min_by(|a, b| a.1.total_cmp(&b.1))
            else {
                continue;
            };
            // Ink wholly off the board is not printed on it.
            if gap >= ink.half && !ink.points.iter().any(|p| boundary.contains_point(*p)) {
                continue;
            }
            if gap == 0. || gap - ink.half + 0.5 < clearance {
                violations.push(Violation {
                    kind: ViolationKind::SilkEdge,
                    message: if self.rules.silk_clearance == 0 {
                        format!("{} is clipped by the board edge", ink.name)
                    } else {
                        format!("{} is past the board edge or within {:.3} mm of it", ink.name, clearance / 1000.)
                    },
                    at: nearest.center(),
                });
            }
        }
        for top in [true, false] {
            let openings: Vec<(Shape, (Point, Point), Opening)> = mask_openings(self, top)
                .into_iter()
                .map(|(shape, _margin, what)| {
                    // An edge the ink only touches is not covered.
                    let open = shape.grown(-1);
                    let bounds = open.bounds();
                    (open, bounds, what)
                })
                .collect();
            for ink in inks.iter().filter(|ink| ink.top == top) {
                let bounds = ink.bounds();
                // A drawing is one opening, however many lines it has. KiCad 10
                // lets the part's own lines and shapes cross it.
                let mut drawings = BTreeSet::new();
                for (open, _, what) in openings.iter().filter(|(_, b, _)| overlaps(bounds, *b)) {
                    if let Opening::Drawing { placement, .. } = *what
                        && ink.drawn_by == Some(self.placements[placement].component)
                    {
                        continue;
                    }
                    if ink.covers(open) && (!matches!(what, Opening::Drawing { .. }) || drawings.insert(*what)) {
                        violations.push(Violation {
                            kind: ViolationKind::SilkOverOpening,
                            message: format!("{} is clipped by the solder mask opening of {}", ink.name, self.opening_name(*what, references)),
                            at: open.center(),
                        });
                    }
                }
            }
            let layer = if top { GraphicLayer::FrontMask } else { GraphicLayer::BackMask };
            let own = self.drawing_on(layer).into_iter().map(|d| (None, d));
            let parts = self.placements.iter().flat_map(|p| p.drawing_on(layer).into_iter().map(|d| (Some(p.component), d)));
            for (part, drawn) in own.chain(parts) {
                let shapes: Vec<Shape> = drawn.shapes().iter().map(|s| s.grown(-1)).collect();
                for ink in inks.iter().filter(|ink| ink.top == top && (part.is_none() || ink.drawn_by != part)) {
                    let bounds = ink.bounds();
                    if let Some(open) = shapes.iter().find(|open| overlaps(bounds, open.bounds()) && ink.covers(open)) {
                        let whose = part.map_or("the board", |id| references.get(&id).map_or("?", String::as_str));
                        violations.push(Violation {
                            kind: ViolationKind::SilkOverOpening,
                            message: format!("{} is clipped by the solder mask opening {whose} draws on {}", ink.name, layer.name()),
                            at: open.center(),
                        });
                    }
                }
            }
        }
    }

    fn opening_name(&self, what: Opening, references: &BTreeMap<Uuid, String>) -> String {
        match what {
            Opening::Via(_) => "a via".into(),
            Opening::PadVia { placement, pad } => format!("a via in {}", self.describe(CopperRef::Pad { placement, pad }, references)),
            Opening::Pad { placement, pad } => self.describe(CopperRef::Pad { placement, pad }, references),
            Opening::Drawing { placement, graphic } => self.describe(CopperRef::Drawing { placement, graphic }, references),
        }
    }
}
