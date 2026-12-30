//! Board manufacturing constraints and named rule areas.
use super::{
    Board, Connectivity, CopperRef, NetClass, Shape, Track, Via, ViaKind, Violation, ViolationKind,
    polygon_contains, ring_area2, ring_edges, segment_distance,
};
use super::net_classes::glob_matches;
use crate::{Point, Uuid};
use serde::{Deserialize, Serialize};
use std::collections::{BTreeMap, BTreeSet};

#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct ViaProtection {
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub capping: Option<bool>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub filling: Option<bool>,
}

impl ViaProtection {
    pub fn is_unspecified(&self) -> bool {
        self.capping.is_none() && self.filling.is_none()
    }

    pub fn with_defaults(self, defaults: Self) -> Self {
        Self {
            capping: self.capping.or(defaults.capping),
            filling: self.filling.or(defaults.filling),
        }
    }
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct RuleAreaRestrictions {
    pub tracks: bool,
    pub vias: bool,
    pub pads: bool,
    pub copperpour: bool,
    pub footprints: bool,
}

impl RuleAreaRestrictions {
    pub fn is_empty(&self) -> bool {
        self == &Self::default()
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct RuleArea {
    pub id: Uuid,
    pub name: String,
    pub layers: Vec<u8>,
    pub outline: Vec<Point>,
    pub restrictions: RuleAreaRestrictions,
    /// Disabled KiCad placement source settings. They are written back without
    /// taking part in placement. An absent placement block is None.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub disabled_placement: Option<BTreeMap<String, String>>,
}

impl RuleArea {
    pub(crate) fn shape(&self) -> Shape {
        Shape::polygon(self.outline.clone(), 0)
    }

    fn encloses_track(&self, track: &Track) -> bool {
        let radius = f64::from(track.width) / 2.;
        track
            .points
            .iter()
            .all(|&point| polygon_contains(&self.outline, point))
            && track.points.windows(2).all(|points| {
                ring_edges(&self.outline)
                    .all(|(a, b)| segment_distance(points[0], points[1], a, b) >= radius)
            })
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CustomConstraint {
    TrackWidth,
    ViaDiameter,
    /// The clearance between two pieces of copper of different nets (KiCad's
    /// `clearance`), for the zone fill and the copper check alike.
    Clearance,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum RuleCondition {
    Track,
    TrackEnclosedBy { area: String },
    ThroughViaHoleAtMost { diameter: i32 },
    /// Any other condition the checks can evaluate, kept with KiCad's own
    /// text so the export writes it back as read.
    Expression { text: String, expression: RuleExpression },
}

/// What a custom rule's condition tests on the object it checks (KiCad's
/// `A`), or, in a clearance rule, on either object of the pair (`B` too).
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "test", rename_all = "snake_case")]
pub enum RuleTest {
    /// `A.Type == 'Track'` or `'Via'`; in a clearance rule also `'Pad'` or
    /// `'Zone'`.
    Type { object: RuleObject },
    /// `A.NetName == '…'`: the name matches, `*` and `?` as wildcards, in
    /// any case, as KiCad compares.
    NetName { net: String },
    /// `A.hasNetclass('…')`: the object's net is in a class whose name
    /// matches, `*` and `?` as wildcards, case counting, as KiCad tests.
    Netclass { class: String },
    /// `A.enclosedByArea('…')`: a track wholly inside the named rule area.
    EnclosedBy { area: String },
    /// `A.Via_Type == 'Through'`.
    ThroughVia,
    /// `A.Hole <= …mm`.
    HoleAtMost { diameter: i32 },
    /// `A.intersectsCourtyard('…')`: the object touches the principal
    /// (own-side) courtyard drawn on a footprint whose reference matches the
    /// pattern, `*` and `?` as wildcards, case counting, as KiCad tests.
    InCourtyard { footprint: String },
}

/// Which copper layers a custom rule applies to, beyond one named layer:
/// KiCad's `(layer outer)` and `(layer inner)`.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RuleLayers {
    Outer,
    Inner,
}

impl RuleLayers {
    pub fn holds(self, layer: u8, count: u8) -> bool {
        let outer = layer == 0 || layer + 1 == count;
        outer == (self == Self::Outer)
    }
}

/// The drawn courtyards custom rules test, built once per check: each
/// placement's reference, the bounds of its principal courtyard, and the
/// courtyard's outline edges on the board.
pub(super) struct RuleCourtyards {
    parts: Vec<(String, (Point, Point), Vec<(Point, Point)>)>,
}

impl RuleCourtyards {
    /// Whether a track's centre line, `width` wide, touches the courtyard of
    /// a footprint whose reference matches `pattern`: an end inside it (by
    /// crossings of the whole outline), or a segment within half the width
    /// of an outline edge.
    fn touches(&self, pattern: &str, points: &[Point], width: i32) -> bool {
        let radius = f64::from(width) / 2.;
        let reach = (radius.ceil() as i32).saturating_add(1);
        self.parts.iter().filter(|(reference, ..)| glob_matches(pattern, reference)).any(
            |(_, (min, max), edges)| {
                let near = points.iter().any(|p| {
                    p.x >= min.x - reach && p.x <= max.x + reach && p.y >= min.y - reach && p.y <= max.y + reach
                }) || points.windows(2).any(|w| {
                    w[0].x.min(w[1].x) <= max.x + reach
                        && w[0].x.max(w[1].x) >= min.x - reach
                        && w[0].y.min(w[1].y) <= max.y + reach
                        && w[0].y.max(w[1].y) >= min.y - reach
                });
                if !near {
                    return false;
                }
                let inside = |p: Point| {
                    let mut crossings = false;
                    for &(a, b) in edges {
                        if (a.y > p.y) != (b.y > p.y) {
                            let x = f64::from(a.x)
                                + (f64::from(p.y) - f64::from(a.y)) * f64::from(b.x - a.x) / f64::from(b.y - a.y);
                            if f64::from(p.x) < x {
                                crossings = !crossings;
                            }
                        }
                    }
                    crossings
                };
                points.iter().any(|&p| inside(p))
                    || points.windows(2).any(|w| {
                        edges.iter().any(|&(a, b)| segment_distance(w[0], w[1], a, b) <= radius)
                    })
            },
        )
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum RuleObject {
    Track,
    Via,
    Pad,
    Zone,
}

/// A custom rule's condition: tests joined by `&&` and `||`.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(tag = "op", rename_all = "snake_case")]
pub enum RuleExpression {
    Test {
        test: RuleTest,
        /// The test is on the other object of a clearance pair (KiCad's `B`).
        #[serde(default, skip_serializing_if = "std::ops::Not::not")]
        other: bool,
    },
    All { of: Vec<RuleExpression> },
    Any { of: Vec<RuleExpression> },
}

/// The object a condition is evaluated on: a track, a via, a pad or a zone,
/// with its net.
pub(super) enum RuleSubject<'a> {
    Track(&'a Track, Option<&'a str>),
    Via(&'a Via, Option<&'a str>),
    Pad(Option<&'a str>),
    Zone(&'a str),
    /// Copper a footprint draws: no net, and none of the types a rule names.
    Drawing,
}

impl RuleSubject<'_> {
    fn net(&self) -> Option<&str> {
        match self {
            Self::Track(_, net) | Self::Via(_, net) | Self::Pad(net) => *net,
            Self::Zone(net) => Some(net),
            Self::Drawing => None,
        }
    }

    fn object(&self) -> Option<RuleObject> {
        Some(match self {
            Self::Track(..) => RuleObject::Track,
            Self::Via(..) => RuleObject::Via,
            Self::Pad(..) => RuleObject::Pad,
            Self::Zone(_) => RuleObject::Zone,
            Self::Drawing => return None,
        })
    }
}

impl Board {
    /// Whether any custom rule tests a courtyard, so the check builds them.
    fn rules_test_courtyards(&self) -> bool {
        self.rules.custom.iter().any(|rule| {
            matches!(&rule.condition, RuleCondition::Expression { expression, .. }
                if expression.tests().iter().any(|test| matches!(test, RuleTest::InCourtyard { .. })))
        })
    }

    /// The courtyards the custom rules test, empty when none does. A
    /// footprint with no drawn courtyard has none, as in KiCad.
    pub(super) fn rule_courtyards(&self, references: &BTreeMap<Uuid, String>) -> RuleCourtyards {
        if !self.rules_test_courtyards() {
            return RuleCourtyards { parts: vec![] };
        }
        let parts = self
            .placements
            .iter()
            .filter_map(|placement| {
                let reference = references.get(&placement.component)?.clone();
                let edges: Vec<(Point, Point)> = placement
                    .footprint
                    .graphics
                    .iter()
                    .filter(|g| g.layer == crate::graphic::GraphicLayer::FrontCourtyard)
                    .filter(|g| !matches!(g.shape, crate::graphic::GraphicShape::Text { .. }))
                    .flat_map(|g| g.strokes(false))
                    .flat_map(|stroke| {
                        let points: Vec<Point> = stroke.into_iter().map(|p| placement.transform(p)).collect();
                        points.windows(2).map(|w| (w[0], w[1])).collect::<Vec<_>>()
                    })
                    .collect();
                let ends: Vec<Point> = edges.iter().flat_map(|&(a, b)| [a, b]).collect();
                let bounds = super::bounds_of(&ends)?;
                Some((reference, bounds, edges))
            })
            .collect();
        RuleCourtyards { parts }
    }
}

impl RuleExpression {
    /// Every test in it, for validation.
    pub fn tests(&self) -> Vec<&RuleTest> {
        match self {
            Self::Test { test, .. } => vec![test],
            Self::All { of } | Self::Any { of } => of.iter().flat_map(Self::tests).collect(),
        }
    }

    /// Whether a test in it is on the other object of a pair (`B`).
    pub fn tests_other(&self) -> bool {
        match self {
            Self::Test { other, .. } => *other,
            Self::All { of } | Self::Any { of } => of.iter().any(Self::tests_other),
        }
    }

    /// Whether it holds of `subject` (KiCad's `A`) and, for a clearance
    /// pair, `other` (`B`). A test on `B` with no pair does not hold.
    fn holds(
        &self,
        board: &Board,
        subject: &RuleSubject<'_>,
        pair: Option<&RuleSubject<'_>>,
        courtyards: &RuleCourtyards,
    ) -> bool {
        match self {
            Self::All { of } => of.iter().all(|e| e.holds(board, subject, pair, courtyards)),
            Self::Any { of } => of.iter().any(|e| e.holds(board, subject, pair, courtyards)),
            Self::Test { test, other } => {
                let subject = match (other, pair) {
                    (false, _) => subject,
                    (true, Some(pair)) => pair,
                    (true, None) => return false,
                };
                let net = subject.net();
                match (test, subject) {
                    (RuleTest::Type { object }, _) => Some(*object) == subject.object(),
                    (RuleTest::NetName { net: name }, _) => {
                        net.is_some_and(|net| glob_matches(&name.to_lowercase(), &net.to_lowercase()))
                    }
                    (RuleTest::Netclass { class }, _) => {
                        net.is_some_and(|net| glob_matches(class, &board.rules.class_of(Some(net)).name))
                    }
                    (RuleTest::EnclosedBy { area }, RuleSubject::Track(track, _)) => {
                        board.rule_areas.iter().any(|region| {
                            region.name == *area && region.layers.contains(&track.layer) && region.encloses_track(track)
                        })
                    }
                    (RuleTest::ThroughVia, RuleSubject::Via(via, _)) => via.kind(board.layer_count) == ViaKind::Through,
                    (RuleTest::HoleAtMost { diameter }, RuleSubject::Via(via, _)) => via.drill <= *diameter,
                    (RuleTest::InCourtyard { footprint }, RuleSubject::Track(track, _)) => {
                        courtyards.touches(footprint, &track.points, track.width)
                    }
                    (RuleTest::InCourtyard { footprint }, RuleSubject::Via(via, _)) => {
                        courtyards.touches(footprint, &[via.at, via.at], via.diameter)
                    }
                    (RuleTest::EnclosedBy { .. }, RuleSubject::Via(..))
                    | (RuleTest::ThroughVia | RuleTest::HoleAtMost { .. }, RuleSubject::Track(..)) => false,
                    // A clearance rule holds only the tests above
                    // ([`CustomRule::is_clearance_expression`]).
                    (
                        RuleTest::EnclosedBy { .. }
                        | RuleTest::ThroughVia
                        | RuleTest::HoleAtMost { .. }
                        | RuleTest::InCourtyard { .. },
                        RuleSubject::Pad(..) | RuleSubject::Zone(_) | RuleSubject::Drawing,
                    ) => false,
                }
            }
        }
    }
}

/// The format version of a document keeping a custom KiCad rule it does not
/// enforce ([`super::DesignRules::unenforced`]): newer than every other, so
/// an earlier build refuses the file instead of dropping the rule on save.
pub const KEPT_RULES_DOCUMENT_VERSION: u32 = 21;

/// The format version of a document with a custom rule whose condition is an
/// expression ([`RuleCondition::Expression`]) or that applies on the outer
/// or inner layers ([`CustomRule::layers`]): newer than every other, so an
/// earlier build refuses the file instead of applying the rule everywhere.
pub const RULE_CONDITIONS_DOCUMENT_VERSION: u32 = 25;

/// A custom KiCad design rule this board does not enforce, kept exactly as
/// its file wrote it so a KiCad export writes it back where it stood.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct KeptRule {
    pub name: String,
    /// The rule's whole `(rule …)` text, as read.
    pub text: String,
    /// How many enforced rules ([`super::DesignRules::custom`]) stood before
    /// it in the file.
    pub after: usize,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CustomRule {
    pub name: String,
    pub constraint: CustomConstraint,
    pub minimum: i32,
    pub condition: RuleCondition,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layer: Option<u8>,
    /// The outer or the inner copper layers, in place of one [`Self::layer`].
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub layers: Option<RuleLayers>,
}

impl CustomRule {
    /// Whether the rule needs [`RULE_CONDITIONS_DOCUMENT_VERSION`].
    pub fn has_conditions(&self) -> bool {
        self.layers.is_some() || matches!(self.condition, RuleCondition::Expression { .. })
    }
    /// Whether the rule applies on copper layer `layer`.
    fn on_layer(&self, layer: u8, count: u8) -> bool {
        self.layer.is_none_or(|own| own == layer) && self.layers.is_none_or(|set| set.holds(layer, count))
    }
    /// Whether the rule needs [`CLEARANCE_RULES_DOCUMENT_VERSION`].
    pub fn is_clearance(&self) -> bool {
        self.constraint == CustomConstraint::Clearance
    }
    /// Whether every test of its condition is one a clearance rule holds of
    /// any copper on either side: the object's kind, net name or net class.
    fn is_clearance_expression(&self) -> bool {
        matches!(&self.condition, RuleCondition::Expression { expression, .. }
            if expression.tests().into_iter().all(|test| matches!(test,
                RuleTest::Type { .. } | RuleTest::NetName { .. } | RuleTest::Netclass { .. })))
    }
}

/// The format version of a document with a custom clearance rule
/// ([`CustomConstraint::Clearance`]): newer than every other, so an earlier
/// build refuses the file instead of filling and checking without the rule.
pub const CLEARANCE_RULES_DOCUMENT_VERSION: u32 = 26;

/// The clearance a pair of copper objects keeps: a custom clearance rule's
/// when one holds of them, else the net classes'. `label` names it in a
/// finding: the rule (`custom rule 'name'`) or the class.
pub(crate) struct PairClearance {
    pub required: i32,
    pub label: String,
}

impl PairClearance {
    pub(crate) fn of_class((required, class): (i32, NetClass)) -> Self {
        Self { required, label: class.name }
    }
}

impl super::DesignRules {
    /// The largest clearance any custom clearance rule asks for, and the
    /// smallest, if there is one.
    pub(crate) fn custom_clearance_range(&self) -> Option<(i32, i32)> {
        self.custom.iter().filter(|rule| rule.is_clearance()).fold(None, |range, rule| {
            let (lo, hi) = range.unwrap_or((rule.minimum, rule.minimum));
            Some((lo.min(rule.minimum), hi.max(rule.minimum)))
        })
    }
}

impl Board {
    pub(crate) fn has_extended_constraints(&self) -> bool {
        !self.rule_areas.is_empty()
            || self.zones.iter().any(|zone| zone.priority.is_some())
            || self.rules.min_track_width.is_some()
            || self.rules.min_via_diameter.is_some()
            || self.rules.min_through_hole_diameter.is_some()
            || !self.rules.custom.is_empty()
            || !self.rules.via_protection.is_unspecified()
            || !self.rules.unenforced.is_empty()
            || self.vias.iter().any(|via| !via.protection.is_unspecified())
    }

    pub(super) fn validate_constraints(&self) -> Result<(), String> {
        let valid_minimum = |value: i32| (0..=100_000_000).contains(&value);
        if [
            self.rules.min_track_width,
            self.rules.min_via_diameter,
            self.rules.min_through_hole_diameter,
        ]
        .into_iter()
        .flatten()
        .any(|value| !valid_minimum(value))
        {
            return Err("Invalid board manufacturing minimum".into());
        }
        let mut ids: BTreeSet<_> = self.zones.iter().map(|zone| zone.id).collect();
        if ids.len() != self.zones.len() {
            return Err("Two copper zones share an ID".into());
        }
        for area in &self.rule_areas {
            if !ids.insert(area.id) {
                return Err(format!("Rule area '{}' shares a zone ID", area.name));
            }
            area.validate(self.layer_count)?;
        }
        let mut names = BTreeSet::new();
        for rule in &self.rules.unenforced {
            if rule.name.trim().is_empty()
                || !names.insert(&rule.name)
                || rule.after > self.rules.custom.len()
                || !crate::kicad::project::custom_rules::is_one_rule(&rule.text)
            {
                return Err(format!("Invalid or duplicate kept KiCad design rule '{}'", rule.name));
            }
        }
        for rule in &self.rules.custom {
            let matches_kind = match &rule.condition {
                RuleCondition::Track | RuleCondition::TrackEnclosedBy { .. } => {
                    rule.constraint == CustomConstraint::TrackWidth
                }
                RuleCondition::ThroughViaHoleAtMost { diameter } => {
                    rule.constraint == CustomConstraint::ViaDiameter && valid_minimum(*diameter)
                }
                RuleCondition::Expression { text, expression } => {
                    let clearance = rule.is_clearance();
                    let pair_tests = expression.tests_other()
                        || expression.tests().into_iter().any(|test| {
                            matches!(test, RuleTest::Type { object: RuleObject::Pad | RuleObject::Zone })
                        });
                    (if clearance { rule.is_clearance_expression() } else { !pair_tests })
                        && !text.trim().is_empty()
                        && !text.contains(['"', '\\', '\n'])
                        && expression.tests().into_iter().all(|test| match test {
                            RuleTest::HoleAtMost { diameter } => valid_minimum(*diameter),
                            RuleTest::EnclosedBy { area } => self.rule_areas.iter().any(|region| region.name == *area),
                            RuleTest::NetName { net } => !net.contains(['\'', '\\']),
                            RuleTest::Netclass { class } => !class.contains(['\'', '\\']),
                            RuleTest::InCourtyard { footprint } => !footprint.is_empty() && !footprint.contains(['\'', '\\']),
                            RuleTest::Type { .. } | RuleTest::ThroughVia => true,
                        })
                }
            };
            if !matches_kind
                || !valid_minimum(rule.minimum)
                || rule.layer.is_some_and(|layer| layer >= self.layer_count)
                || (rule.layer.is_some() && rule.layers.is_some())
                || rule.name.trim().is_empty()
                || !names.insert(&rule.name)
            {
                return Err(format!(
                    "Invalid or duplicate custom design rule '{}'",
                    rule.name
                ));
            }
            if let RuleCondition::TrackEnclosedBy { area } = &rule.condition
                && (area.is_empty()
                    || area.contains(['\'', '*', '?', '\\'])
                    || !self.rule_areas.iter().any(|region| region.name == *area))
            {
                return Err(format!(
                    "Custom design rule '{}' refers to missing or unsupported rule area '{area}'",
                    rule.name
                ));
            }
        }
        Ok(())
    }

    /// The custom clearance rule that holds of the pair `a` and `b` on some
    /// copper layer from `layers.0` to `layers.1`, as KiCad 9 and 10 apply
    /// them: the last such rule in the file, whichever of the pair it names
    /// `A`, in place of the net classes' and any zone's own clearance.
    pub(super) fn custom_clearance(
        &self,
        a: &RuleSubject<'_>,
        b: &RuleSubject<'_>,
        layers: (u8, u8),
    ) -> Option<PairClearance> {
        let none = RuleCourtyards { parts: vec![] };
        self.rules.custom.iter().rev().filter(|rule| rule.is_clearance()).find_map(|rule| {
            let RuleCondition::Expression { expression, .. } = &rule.condition else { return None };
            let on_layer = (layers.0..=layers.1).any(|layer| rule.on_layer(layer, self.layer_count));
            let holds = on_layer
                && (expression.holds(self, a, Some(b), &none) || expression.holds(self, b, Some(a), &none));
            holds.then(|| PairClearance { required: rule.minimum, label: format!("custom rule '{}'", rule.name) })
        })
    }

    /// The clearance the pair keeps: [`Self::custom_clearance`]'s, else the
    /// net classes' (`classes`).
    pub(super) fn pair_clearance(
        &self,
        a: &RuleSubject<'_>,
        b: &RuleSubject<'_>,
        layers: (u8, u8),
        classes: impl FnOnce() -> (i32, NetClass),
    ) -> PairClearance {
        self.custom_clearance(a, b, layers).unwrap_or_else(|| PairClearance::of_class(classes()))
    }

    /// A copper item as a custom rule sees it. A via of a pad's grid,
    /// numbered after the board's own vias, is part of its pad.
    pub(super) fn rule_subject<'a>(&'a self, owner: CopperRef, net: Option<&'a str>) -> RuleSubject<'a> {
        match owner {
            CopperRef::Track { track, .. } => RuleSubject::Track(&self.tracks[track], net),
            CopperRef::Via(via) => self.vias.get(via).map_or(RuleSubject::Pad(net), |via| RuleSubject::Via(via, net)),
            CopperRef::Pad { .. } => RuleSubject::Pad(net),
            CopperRef::Drawing { .. } => RuleSubject::Drawing,
        }
    }

    pub(super) fn track_minimum(
        &self,
        track: &Track,
        net: Option<&str>,
        courtyards: &RuleCourtyards,
        legacy: (i32, String),
    ) -> (i32, String) {
        // KiCad applies the last matching custom rule before the board setting.
        for rule in self.rules.custom.iter().rev() {
            if rule.constraint != CustomConstraint::TrackWidth
                || !rule.on_layer(track.layer, self.layer_count)
            {
                continue;
            }
            let matches = match &rule.condition {
                RuleCondition::Track => true,
                RuleCondition::TrackEnclosedBy { area } => self.rule_areas.iter().any(|region| {
                    region.name == *area
                        && region.layers.contains(&track.layer)
                        && region.encloses_track(track)
                }),
                RuleCondition::ThroughViaHoleAtMost { .. } => false,
                RuleCondition::Expression { expression, .. } => {
                    expression.holds(self, &RuleSubject::Track(track, net), None, courtyards)
                }
            };
            if matches {
                return (rule.minimum, format!("custom rule '{}'", rule.name));
            }
        }
        self.rules
            .min_track_width
            .map_or(legacy, |value| (value, "board minimum track width".into()))
    }

    pub(super) fn via_minimum(&self, via: &Via, net: Option<&str>, courtyards: &RuleCourtyards) -> Option<(i32, String)> {
        let (from, to) = via.layers(self.layer_count);
        for rule in self.rules.custom.iter().rev() {
            if rule.constraint != CustomConstraint::ViaDiameter
                || !(from..=to).any(|layer| rule.on_layer(layer, self.layer_count))
            {
                continue;
            }
            let matches = match &rule.condition {
                RuleCondition::ThroughViaHoleAtMost { diameter } => {
                    via.kind(self.layer_count) == ViaKind::Through && via.drill <= *diameter
                }
                RuleCondition::Expression { expression, .. } => {
                    expression.holds(self, &RuleSubject::Via(via, net), None, courtyards)
                }
                RuleCondition::Track | RuleCondition::TrackEnclosedBy { .. } => false,
            };
            if matches {
                return Some((rule.minimum, format!("custom rule '{}'", rule.name)));
            }
        }
        self.rules
            .min_via_diameter
            .map(|value| (value, "board minimum via diameter".into()))
    }

    pub(super) fn check_rule_areas(
        &self,
        conn: &Connectivity,
        references: &BTreeMap<Uuid, String>,
        violations: &mut Vec<Violation>,
    ) {
        for area in self
            .rule_areas
            .iter()
            .filter(|area| !area.restrictions.is_empty())
        {
            let shape = area.shape();
            let flags = &area.restrictions;
            let label = if area.name.is_empty() {
                "unnamed"
            } else {
                &area.name
            };
            let mut reported = BTreeSet::new();
            for item in &conn.items {
                let (forbidden, object) = match item.owner {
                    CopperRef::Track { track, .. } => {
                        (flags.tracks, CopperRef::Track { track, segment: 0 })
                    }
                    CopperRef::Via(_) => (flags.vias, item.owner),
                    CopperRef::Pad { .. } => (flags.pads, item.owner),
                    // KiCad 9 and 10 hold no keepout against drawn copper.
                    CopperRef::Drawing { .. } => continue,
                };
                if forbidden
                    && area
                        .layers
                        .iter()
                        .any(|layer| (item.layers.0..=item.layers.1).contains(layer))
                    && item.shape.distance(&shape) == 0.
                    && reported.insert(object)
                {
                    violations.push(Violation {
                        kind: ViolationKind::Keepout,
                        message: format!(
                            "{} intersects keepout '{label}'",
                            self.describe(item.owner, references)
                        ),
                        at: item.shape.center(),
                    });
                }
            }
            if flags.footprints {
                for placement in &self.placements {
                    let layer = if placement.bottom {
                        self.layer_count - 1
                    } else {
                        0
                    };
                    if !area.layers.contains(&layer) {
                        continue;
                    }
                    let (min, max) = placement.courtyard();
                    if (Shape::Rect { min, max }).distance(&shape) == 0. {
                        let name = references
                            .get(&placement.component)
                            .map_or("?", String::as_str);
                        violations.push(Violation {
                            kind: ViolationKind::Keepout,
                            message: format!("Footprint {name} intersects keepout '{label}'"),
                            at: placement.at,
                        });
                    }
                }
            }
            if flags.copperpour {
                for zone in self
                    .zones
                    .iter()
                    .filter(|zone| area.layers.contains(&zone.layer))
                {
                    if let Some(piece) = zone.fill.iter().find(|piece| piece.distance(&shape) == 0.)
                    {
                        violations.push(Violation {
                            kind: ViolationKind::Keepout,
                            message: format!(
                                "Copper pour '{}' intersects keepout '{label}'",
                                zone.net
                            ),
                            at: piece.marker(),
                        });
                    }
                }
            }
        }
    }
}

impl RuleArea {
    pub(crate) fn validate(&self, layer_count: u8) -> Result<(), String> {
        if self.layers.is_empty()
            || self.layers.iter().any(|&layer| layer >= layer_count)
            || self.layers.iter().copied().collect::<BTreeSet<_>>().len() != self.layers.len()
            || self.outline.len() < 3
            || self
                .outline
                .iter()
                .any(|p| p.x.abs_diff(0) > 100_000_000 || p.y.abs_diff(0) > 100_000_000)
            || ring_area2(&self.outline) == 0
            || self.disabled_placement.as_ref().is_some_and(|fields| {
                fields.keys().any(|key| {
                    key.is_empty()
                        || key == "enabled"
                        || !key.bytes().all(|b| b.is_ascii_alphanumeric() || b == b'_')
                })
            })
        {
            return Err(format!(
                "Rule area '{}' has invalid copper layers or an invalid outline",
                self.name
            ));
        }
        Ok(())
    }
}
