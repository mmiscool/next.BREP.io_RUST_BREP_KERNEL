//! KiCad custom design rules: the supported subset is enforced, and every
//! other rule KiCad accepts is kept as written ([`crate::board::KeptRule`]),
//! named in a warning, and written back by the KiCad export.
use super::{Board, Expr, Refusals, layer as layer_index, parse, scalar};
use crate::board::{
    CustomConstraint, CustomRule, KeptRule, RuleCondition, RuleExpression, RuleLayers, RuleObject, RuleTest,
};
use std::collections::BTreeSet;

/// KiCad rule files contain a sequence of top-level S-expressions and allow
/// hash comments outside their quoted strings.
fn parse_file(text: &str) -> Result<Expr, String> {
    let mut body = String::from("(rules\n");
    let mut quoted = false;
    let mut escaped = false;
    let mut comment = false;
    for c in text.chars() {
        if comment {
            if c == '\n' {
                comment = false;
                body.push(c);
            }
            continue;
        }
        if !quoted && c == '#' {
            comment = true;
            continue;
        }
        body.push(c);
        if escaped {
            escaped = false;
        } else if quoted && c == '\\' {
            escaped = true;
        } else if c == '"' {
            quoted = !quoted;
        }
    }
    body.push_str("\n)");
    parse(&body)
}

/// The text of each top-level expression of a rule file, in order, as
/// written (comments inside one are kept with it).
fn top_level(text: &str) -> Vec<&str> {
    let mut spans = Vec::new();
    let (mut depth, mut start) = (0usize, 0usize);
    let (mut quoted, mut escaped, mut comment) = (false, false, false);
    for (index, c) in text.char_indices() {
        if comment {
            comment = c != '\n';
            continue;
        }
        if quoted {
            if escaped {
                escaped = false;
            } else if c == '\\' {
                escaped = true;
            } else if c == '"' {
                quoted = false;
            }
            continue;
        }
        match c {
            '#' => comment = true,
            '"' => quoted = true,
            '(' => {
                if depth == 0 {
                    start = index;
                }
                depth += 1;
            }
            ')' if depth > 0 => {
                depth -= 1;
                if depth == 0 {
                    spans.push(&text[start..=index]);
                }
            }
            _ => {}
        }
    }
    spans
}

/// Whether `text` is one whole `(rule …)` expression, as a kept rule must be.
/// Read again each kept rule ([`crate::board::DesignRules::unenforced`]) that
/// this build enforces, in its place among the enforced ones: a document saved
/// by an earlier build enforces what the importer would enforce now. Returns
/// whether any was.
pub(crate) fn enforce_kept(board: &mut Board) -> bool {
    if board.rules.unenforced.is_empty() {
        return false;
    }
    // The rules in file order, enforced (Ok) and kept (Err).
    let custom = std::mem::take(&mut board.rules.custom);
    let mut kept = std::mem::take(&mut board.rules.unenforced).into_iter().peekable();
    let mut order = Vec::new();
    for (index, rule) in custom.into_iter().enumerate() {
        while let Some(rule) = kept.next_if(|rule| rule.after <= index) {
            order.push(Err(rule));
        }
        order.push(Ok(rule));
    }
    order.extend(kept.map(Err));
    let mut changed = false;
    for item in &mut order {
        if let Err(rule) = item
            && let Ok(read) = parse_file(&rule.text).and_then(|root| read_rule(&root.list()[1], board))
        {
            *item = Ok(read);
            changed = true;
        }
    }
    for item in order {
        match item {
            Ok(rule) => board.rules.custom.push(rule),
            Err(mut rule) => {
                rule.after = board.rules.custom.len();
                board.rules.unenforced.push(rule);
            }
        }
    }
    changed
}

pub(crate) fn is_one_rule(text: &str) -> bool {
    top_level(text).as_slice() == [text.trim()]
        && parse_file(text).is_ok_and(|root| root.list().len() == 2 && root.list()[1].head() == "rule")
}

/// The warning naming each rule kept and not enforced, with why.
pub(super) fn warning(board: &Board) -> Option<String> {
    let kept = &board.rules.unenforced;
    (!kept.is_empty()).then(|| {
        let names: Vec<_> = kept.iter().map(|rule| format!("'{}'", rule.name)).collect();
        format!(
            "Custom KiCad design rules not enforced by BREP's checks (kept as written and exported back): {}",
            names.join(", ")
        )
    })
}

fn micrometres(value: &str) -> Result<i32, String> {
    let number = value
        .strip_suffix("mm")
        .and_then(|n| n.parse::<f64>().ok())
        .filter(|n| (0. ..=1000.).contains(n))
        .ok_or_else(|| format!("'{value}' needs a nonnegative value in mm"))?
        * 1000.;
    if (number - number.round()).abs() > 1e-6 {
        return Err(format!("'{value}' exceeds whole-micrometre rule precision"));
    }
    Ok(number.round() as i32)
}

fn string_literal(value: &str) -> Option<&str> {
    let content = value.strip_prefix('\'')?.strip_suffix('\'')?;
    (!content.contains(['\'', '\\'])).then_some(content)
}

// Whitespace is insignificant except inside the condition's string literals.
fn compact(text: &str) -> String {
    let mut literal = false;
    text.chars()
        .filter(|&c| {
            if c == '\'' {
                literal = !literal;
            }
            literal || !c.is_whitespace()
        })
        .collect()
}

/// A condition in one of the simple forms BREP has always held, or else an
/// expression of the tests the checks evaluate ([`RuleExpression`]).
fn condition(text: &str, kind: CustomConstraint) -> Result<RuleCondition, String> {
    simple_condition(text, kind).or_else(|_| {
        if text.contains(['"', '\\', '\n']) {
            return Err(format!("unsupported condition '{text}'"));
        }
        let compact = compact(text);
        let mut parser = Parser { rest: &compact, pair: kind == CustomConstraint::Clearance };
        let expression = parser.all().filter(|_| parser.rest.is_empty());
        expression
            .map(|expression| RuleCondition::Expression { text: text.to_owned(), expression })
            .ok_or_else(|| format!("unsupported condition '{text}'"))
    })
}

/// A recursive-descent reader of a compacted condition: `&&` of `||` of
/// tests or bracketed conditions. `||` binds the tighter, as KiCad 10.0.9's
/// own check reads `a || b && c` as `(a || b) && c` and `c && b || a` as
/// `c && (b || a)`. A clearance rule's tests are of either object of the
/// pair (`A.` or `B.`), and of the kinds and nets of both
/// ([`crate::board::CustomRule`]'s clearance tests); every other rule's are of
/// `A.`, a track or a via.
struct Parser<'a> {
    rest: &'a str,
    pair: bool,
}

impl Parser<'_> {
    fn eat(&mut self, token: &str) -> bool {
        match self.rest.strip_prefix(token) {
            Some(rest) => {
                self.rest = rest;
                true
            }
            None => false,
        }
    }

    fn joined(mut of: Vec<RuleExpression>, any: bool) -> RuleExpression {
        match (of.len(), any) {
            (1, _) => of.remove(0),
            (_, true) => RuleExpression::Any { of },
            (_, false) => RuleExpression::All { of },
        }
    }

    fn all(&mut self) -> Option<RuleExpression> {
        let mut of = vec![self.any()?];
        while self.eat("&&") {
            of.push(self.any()?);
        }
        Some(Self::joined(of, false))
    }

    fn any(&mut self) -> Option<RuleExpression> {
        let mut of = vec![self.term()?];
        while self.eat("||") {
            of.push(self.term()?);
        }
        Some(Self::joined(of, true))
    }

    fn term(&mut self) -> Option<RuleExpression> {
        if self.eat("(") {
            let inner = self.all()?;
            return self.eat(")").then_some(inner);
        }
        let other = self.pair && self.eat("B.");
        if !other && !self.eat("A.") {
            return None;
        }
        self.test().map(|test| RuleExpression::Test { test, other })
    }

    /// A quoted literal: `'…'`.
    fn literal(&mut self) -> Option<String> {
        let body = self.rest.strip_prefix('\'')?;
        let end = body.find('\'')?;
        let value = &body[..end];
        self.rest = &body[end + 1..];
        (!value.contains('\\')).then(|| value.to_owned())
    }

    /// `name('…')`.
    fn call(&mut self, name: &str) -> Option<String> {
        if !self.eat(name) || !self.eat("(") {
            return None;
        }
        let value = self.literal()?;
        self.eat(")").then_some(value)
    }

    /// One test, after its `A.` or `B.`.
    fn test(&mut self) -> Option<RuleTest> {
        let saved = self.rest;
        let test = if self.eat("Type==") {
            let object = self.literal().filter(|o| !o.contains(['*', '?']))?;
            let named = |name: &str| object.eq_ignore_ascii_case(name);
            if named("Track") {
                RuleTest::Type { object: RuleObject::Track }
            } else if named("Via") {
                RuleTest::Type { object: RuleObject::Via }
            } else if self.pair && named("Pad") {
                RuleTest::Type { object: RuleObject::Pad }
            } else if self.pair && named("Zone") {
                RuleTest::Type { object: RuleObject::Zone }
            } else {
                return None;
            }
        } else if self.eat("NetName==") {
            RuleTest::NetName { net: self.literal()? }
        } else if self.rest.starts_with("hasNetclass(") {
            RuleTest::Netclass { class: self.call("hasNetclass")? }
        } else if self.pair {
            // The other tests read only the object a width rule checks.
            self.rest = saved;
            return None;
        } else if self.rest.starts_with("enclosedByArea(") {
            let area = self.call("enclosedByArea").filter(|a| !a.is_empty() && !a.contains(['*', '?']))?;
            RuleTest::EnclosedBy { area }
        } else if self.rest.starts_with("intersectsCourtyard(") {
            let footprint = self.call("intersectsCourtyard").filter(|f| !f.is_empty())?;
            RuleTest::InCourtyard { footprint }
        } else if self.eat("Via_Type==") {
            self.literal().filter(|t| t.eq_ignore_ascii_case("Through"))?;
            RuleTest::ThroughVia
        } else if self.eat("Hole<=") {
            let end = self.rest.find("mm")? + 2;
            let diameter = micrometres(&self.rest[..end]).ok()?;
            self.rest = &self.rest[end..];
            RuleTest::HoleAtMost { diameter }
        } else {
            self.rest = saved;
            return None;
        };
        Some(test)
    }
}

fn simple_condition(text: &str, kind: CustomConstraint) -> Result<RuleCondition, String> {
    let compact = compact(text);
    let unsupported = || format!("unsupported condition '{text}'");
    let after_type = compact.strip_prefix("A.Type==").ok_or_else(unsupported)?;
    let Some((object, clauses)) = after_type
        .strip_prefix('\'')
        .and_then(|s| s.split_once('\''))
    else {
        return Err(unsupported());
    };
    match kind {
        CustomConstraint::TrackWidth if object.eq_ignore_ascii_case("Track") => {
            if clauses.is_empty() {
                return Ok(RuleCondition::Track);
            }
            let area = clauses
                .strip_prefix("&&A.enclosedByArea(")
                .and_then(|s| s.strip_suffix(')'))
                .and_then(string_literal)
                .filter(|s| !s.is_empty() && !s.contains(['*', '?']))
                .ok_or_else(unsupported)?;
            Ok(RuleCondition::TrackEnclosedBy {
                area: area.to_owned(),
            })
        }
        CustomConstraint::ViaDiameter if object.eq_ignore_ascii_case("Via") => {
            let (via_type, hole) = clauses
                .strip_prefix("&&A.Via_Type==")
                .and_then(|s| s.split_once("&&A.Hole<="))
                .ok_or_else(unsupported)?;
            if !string_literal(via_type).is_some_and(|s| s.eq_ignore_ascii_case("Through")) {
                return Err(unsupported());
            }
            Ok(RuleCondition::ThroughViaHoleAtMost {
                diameter: micrometres(hole)?,
            })
        }
        _ => Err(unsupported()),
    }
}

fn read_rule(node: &Expr, board: &Board) -> Result<CustomRule, String> {
    let name = node.arg(1);
    if name.trim().is_empty() {
        return Err("custom KiCad design rule needs a name".into());
    }
    let mut seen = BTreeSet::new();
    for field in node.list().iter().skip(2) {
        if !matches!(field.head(), "constraint" | "condition" | "layer")
            || !seen.insert(field.head())
        {
            return Err(format!(
                "unsupported or duplicate clause '{}'",
                field.head()
            ));
        }
    }
    let constraint = node.required("constraint")?;
    let kind = match constraint.arg(1) {
        "track_width" => CustomConstraint::TrackWidth,
        "via_diameter" => CustomConstraint::ViaDiameter,
        "clearance" => CustomConstraint::Clearance,
        other => return Err(format!("unsupported constraint '{other}'")),
    };
    let min = constraint.required("min")?;
    if constraint.list().len() != 3 || min.list().len() != 2 {
        return Err(format!(
            "constraint '{}' needs exactly one minimum",
            constraint.arg(1)
        ));
    }
    let when = node.required("condition")?;
    if when.list().len() != 2 {
        return Err("expected one condition expression".into());
    }
    let condition = condition(when.arg(1), kind)?;
    let areas: Vec<&String> = match &condition {
        RuleCondition::TrackEnclosedBy { area } => vec![area],
        RuleCondition::Expression { expression, .. } => expression
            .tests()
            .into_iter()
            .filter_map(|test| match test {
                RuleTest::EnclosedBy { area } => Some(area),
                _ => None,
            })
            .collect(),
        _ => vec![],
    };
    if let Some(area) = areas.into_iter().find(|area| !board.rule_areas.iter().any(|region| &region.name == *area)) {
        return Err(format!("condition refers to missing rule area '{area}'"));
    }
    let (mut layer, mut layers) = (None, None);
    if let Some(item) = node.child("layer") {
        if item.list().len() != 2 {
            return Err("expected one copper layer".into());
        }
        match item.arg(1) {
            "outer" => layers = Some(RuleLayers::Outer),
            "inner" => layers = Some(RuleLayers::Inner),
            name => layer = Some(layer_index(name, board.layer_count)?),
        }
    }
    Ok(CustomRule {
        name: name.to_owned(),
        constraint: kind,
        minimum: micrometres(min.arg(1))?,
        condition,
        layer,
        layers,
    })
}

pub(super) fn read(
    text: &str,
    board: &mut Board,
    file: &str,
    refusals: &mut Refusals,
) -> Result<(), String> {
    if text.trim().is_empty() {
        return Ok(());
    }
    let Some(root) = refusals.note(file, || "rules".into(), parse_file(text))? else {
        return Ok(());
    };
    if !root
        .list()
        .get(1)
        .is_some_and(|node| node.head() == "version" && scalar(node, "1"))
    {
        refusals.note(
            file,
            || "version".into(),
            Err::<(), _>("unsupported custom KiCad design rules version".into()),
        )?;
        return Ok(());
    }
    // The version is the first expression; each rule's own text follows.
    let texts = top_level(text);
    let mut names = BTreeSet::new();
    for (index, node) in root.list().iter().skip(2).enumerate() {
        let name = node.arg(1);
        let label = if name.is_empty() { node.head() } else { name };
        let parsed = if node.head() != "rule" {
            Err(format!("unsupported rule file entry '{}'", node.head()))
        } else if name.trim().is_empty() {
            Err("custom KiCad design rule needs a name".into())
        } else if !names.insert(name) {
            Err("duplicate rule name".into())
        } else {
            // A rule the checks cannot hold is kept as written, not refused.
            match (read_rule(node, board), texts.get(index + 1)) {
                (Ok(rule), _) => {
                    board.rules.custom.push(rule);
                    continue;
                }
                (Err(_), Some(text)) if is_one_rule(text) => {
                    let after = board.rules.custom.len();
                    board.rules.unenforced.push(KeptRule { name: name.to_owned(), text: (*text).to_owned(), after });
                    continue;
                }
                (Err(why), _) => Err(why),
            }
        };
        let parsed: Result<(), String> =
            parsed.map_err(|why| format!("custom KiCad design rules: rule '{label}': {why}"));
        refusals.note(file, || label.to_owned(), parsed)?;
    }
    Ok(())
}
