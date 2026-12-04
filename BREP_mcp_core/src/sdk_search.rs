//! Ranked search for the `sdk` tool (MCP-046).
//!
//! BM25 over a few weighted fields of each document (an action or a guide),
//! with words split on case, digits and punctuation and a light stemmer, so
//! "fillets", "Fillet" and `fillet_edges` meet. Each hit says which field
//! matched best and carries a snippet of the text around the match, so an
//! agent can judge a hit without a second call. Built per search: the
//! catalogue is a few hundred short documents.
use std::collections::HashMap;

const K1: f64 = 1.2;
const B: f64 = 0.75;

/// A field of a searchable document and its weight in the score.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Field {
    Path,
    Summary,
    Arguments,
    Description,
}

impl Field {
    fn weight(self) -> f64 {
        match self { Field::Path => 3.0, Field::Summary => 2.0, Field::Arguments => 1.5, Field::Description => 1.0 }
    }
    pub fn name(self) -> &'static str {
        match self { Field::Path => "name", Field::Summary => "summary", Field::Arguments => "arguments", Field::Description => "description" }
    }
}

/// One searchable document: its fields' texts.
pub struct Doc<'a> {
    pub fields: Vec<(Field, std::borrow::Cow<'a, str>)>,
}

/// A ranked hit: the document's index, its score and the field that scored most.
#[derive(Debug, Clone)]
pub struct Hit {
    pub doc: usize,
    pub score: f64,
    pub field: Field,
    /// How many of the query's distinct words the document holds.
    pub matched: usize,
}

/// Words of `text`, lower-cased and stemmed: split on anything not a letter
/// or digit and between a lower-case letter and an upper-case one
/// (`holeType` is `hole`, `type`).
pub fn words(text: &str) -> Vec<String> {
    let mut out = Vec::new();
    let mut word = String::new();
    let mut prev_lower = false;
    for c in text.chars() {
        if c.is_alphanumeric() {
            if c.is_uppercase() && prev_lower && !word.is_empty() {
                out.push(stem(&word));
                word.clear();
            }
            prev_lower = c.is_lowercase() || c.is_ascii_digit();
            word.extend(c.to_lowercase());
        } else {
            if !word.is_empty() { out.push(stem(&word)); word.clear(); }
            prev_lower = false;
        }
    }
    if !word.is_empty() { out.push(stem(&word)); }
    out
}

/// A light stemmer: plural `s`, `ing`, `ed` (each only on a word long enough
/// to keep a stem of three letters), so a query's inflection rarely misses.
pub fn stem(word: &str) -> String {
    let w = word;
    let n = w.chars().count();
    if !w.is_ascii() { return w.to_string(); }
    if n > 5 && w.ends_with("ing") { return w[..w.len() - 3].to_string(); }
    if n > 4 && w.ends_with("ies") { return format!("{}y", &w[..w.len() - 3]); }
    if n > 4 && w.ends_with("ed") && !w.ends_with("eed") { return w[..w.len() - 2].to_string(); }
    if n > 3 && w.ends_with('s') && !w.ends_with("ss") && !w.ends_with("us") && !w.ends_with("is") { return w[..w.len() - 1].to_string(); }
    w.to_string()
}

/// How much a word counts when it only shares a prefix with a query word.
const PREFIX_WEIGHT: f64 = 0.6;

/// One word is the other's beginning, and the shorter has three letters or more.
fn related(a: &str, b: &str) -> bool {
    let (short, long) = if a.len() <= b.len() { (a, b) } else { (b, a) };
    short.len() >= 3 && long.starts_with(short)
}

/// Verbs agents use for changing a value, and the catalogue's words for it:
/// "edit the hole's parameters" is `feature_set_params` ("Replace a
/// feature's inputParams").
const CHANGE_VERBS: &[&str] = &["edit", "update", "updat", "change", "chang", "modify", "modifi", "set", "replace", "replac", "patch", "write"];

fn synonyms(a: &str, b: &str) -> bool {
    a != b && CHANGE_VERBS.contains(&a) && CHANGE_VERBS.contains(&b)
}

/// Rank `docs` for `query`. Documents that match no query word are left out;
/// ties keep the documents' order.
pub fn rank(docs: &[Doc], query: &str) -> Vec<Hit> {
    let mut terms = words(query);
    terms.sort();
    terms.dedup();
    if terms.is_empty() { return Vec::new(); }
    // Per field: each document's word counts and length, and the average length.
    let fields = [Field::Path, Field::Summary, Field::Arguments, Field::Description];
    let counted: Vec<Vec<(HashMap<String, u32>, usize)>> = docs.iter().map(|d| {
        fields.iter().map(|f| {
            let mut counts: HashMap<String, u32> = HashMap::new();
            let mut len = 0;
            for (_, text) in d.fields.iter().filter(|(g, _)| g == f) {
                for w in words(text) { *counts.entry(w).or_default() += 1; len += 1; }
            }
            (counts, len)
        }).collect()
    }).collect();
    let n = docs.len() as f64;
    let average: Vec<f64> = (0..fields.len()).map(|i| {
        (counted.iter().map(|c| c[i].1).sum::<usize>() as f64 / n.max(1.0)).max(1.0)
    }).collect();
    // Each query word also meets the catalogue's words it is a prefix of, or
    // that are a prefix of it (`params` and `parameters`, `doc` and
    // `document`), at less weight than the word itself.
    let mut vocabulary: Vec<&String> = counted.iter().flat_map(|c| c.iter().flat_map(|(counts, _)| counts.keys())).collect();
    vocabulary.sort();
    vocabulary.dedup();
    let forms: Vec<Vec<(&String, f64)>> = terms.iter().map(|t| vocabulary.iter().filter_map(|&w| {
        if w == t { Some((w, 1.0)) } else if related(t, w) || synonyms(t, w) { Some((w, PREFIX_WEIGHT)) } else { None }
    }).collect()).collect();
    let mut hits = Vec::new();
    for (index, doc) in counted.iter().enumerate() {
        let mut score = 0.0;
        let mut best = (0.0, Field::Description);
        let mut matched = 0;
        for forms in &forms {
            let holds = |c: &[(HashMap<String, u32>, usize)]| c.iter().any(|(counts, _)| forms.iter().any(|(w, _)| counts.contains_key(*w)));
            if holds(doc) { matched += 1; }
            let df = counted.iter().filter(|c| holds(c)).count() as f64;
            if df == 0.0 { continue; }
            let idf = ((n - df + 0.5) / (df + 0.5) + 1.0).ln();
            for (i, field) in fields.iter().enumerate() {
                let (counts, len) = &doc[i];
                let tf: f64 = forms.iter().filter_map(|(w, weight)| counts.get(*w).map(|&c| c as f64 * weight)).sum();
                if tf == 0.0 { continue; }
                let part = field.weight() * idf * tf * (K1 + 1.0) / (tf + K1 * (1.0 - B + B * *len as f64 / average[i]));
                score += part;
                if part > best.0 { best = (part, *field); }
            }
        }
        if score > 0.0 { hits.push(Hit { doc: index, score, field: best.1, matched }); }
    }
    hits.sort_by(|a, b| b.score.partial_cmp(&a.score).unwrap_or(std::cmp::Ordering::Equal).then(a.doc.cmp(&b.doc)));
    hits
}

/// About `width` characters of `text` around the first query word it holds,
/// on word boundaries, with `…` where it was cut; `None` when it holds none.
pub fn snippet(text: &str, query: &str, width: usize) -> Option<String> {
    let terms = words(query);
    // Byte offsets of each word in `text`, so a stemmed match maps back.
    let mut at = None;
    let mut start = None;
    for (i, c) in text.char_indices().chain(std::iter::once((text.len(), ' '))) {
        if c.is_alphanumeric() {
            start.get_or_insert(i);
        } else if let Some(s) = start.take() {
            if words(&text[s..i]).iter().any(|w| terms.contains(w)) { at = Some(s); break; }
        }
    }
    let at = at?;
    let half = width / 2;
    let mut from = at.saturating_sub(half);
    while !text.is_char_boundary(from) { from -= 1; }
    if from > 0 { from = text[from..].find(' ').map_or(from, |s| from + s + 1); }
    let mut to = (from + width).min(text.len());
    while !text.is_char_boundary(to) { to += 1; }
    if to < text.len() { to = text[..to].rfind(' ').filter(|&e| e > at).unwrap_or(to); }
    let body = text[from..to].split_whitespace().collect::<Vec<_>>().join(" ");
    Some(format!("{}{}{}", if from > 0 { "…" } else { "" }, body, if to < text.len() { "…" } else { "" }))
}

