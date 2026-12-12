//! The Colour field: one optional `colour` param on every feature that makes or
//! reshapes bodies, a `#RRGGBB` literal or an expression (`rgb(r, g, b)`, or any
//! expression giving `0xRRGGBB`), so a colour can follow a family column, a
//! configurator member or a variable.
//!
//! # What it colours
//!
//! * every FACE (and edge) the feature gives its name that ends up on a body
//!   coloured by ANOTHER feature: a marker disc extruded and unioned into a
//!   body colours the disc's own faces and nothing else of the body, a cut
//!   tool's walls in the body take the tool's. On the feature's own body its
//!   faces show the body's colour, so a colour picked on the body reaches them;
//! * every SOLID the feature makes: a solid takes the field of the feature that
//!   first produced its name, or, when that feature has none, the field of the
//!   feature its name starts with (`E17::UNION` is the body `E17` started, after
//!   unions). A solid's faces with no colour of their own show the solid's.
//!
//! A colour set on a name in the UI (the metadata store) beats the field, the
//! field beats a Pattern or Mirror copy's inherited colour, and that beats the
//! default. The resolution lives with the view's resolver (brep-render
//! `shown_color`), which every export uses too.
//!
//! # Out of the run's cache key
//!
//! A recolour reruns NO geometry: the field is left out of the feature's cache
//! fingerprint (`descriptor_fingerprint`), and the colours are worked out here,
//! at the tail of every run, from the run's results, cached or not. They go into
//! a side map of their own ([`scene_field_colours`]), never into the metadata
//! store, whose records ride snapshots and the early-cutoff stamps and are
//! saved with the document: a field colour is derived, not stored.
//!
//! A field that does not read as a colour is the feature's error, and nothing
//! else: the feature's bodies are built and shown as before, in the colour they
//! would have without the field.
use std::cell::RefCell;
use std::collections::HashMap;

use super::{Env, FeatureResult, HistoryRequest};

/// The param every body-making feature carries.
pub const PARAM: &str = "colour";

/// Feature types that make no body of their own, so the field would do
/// nothing: references, sketches and curves, assembly placements (a
/// component shows its part's colours), and welds (their bead has its own
/// weld colour).
const NO_BODY: &[&str] = &["D", "P", "S", "S3D", "SP", "WP", "HX", "ACOMP", "APAT"];

/// Whether a feature type carries the Colour field.
pub fn takes_colour(feature_type: &str) -> bool {
    let feature_type = feature_type.trim();
    !NO_BODY.iter().any(|other| other.eq_ignore_ascii_case(feature_type))
        && !feature_type.to_ascii_uppercase().starts_with("WELD")
}

/// The Colour field's schema, drawn beside Suppress.
pub fn colour_schema() -> serde_json::Value {
    serde_json::json!({
        "type": "colour_expression",
        "default_value": "",
        "group": "Suppress",
        "label": "Colour",
        "hint": "The colour of the bodies and faces this feature makes: #RRGGBB, or an expression such as rgb(200, 40, 40) or rgb(r, g, b) with variables (each 0 to 255). Empty leaves them as they are. A colour picked on a body or face in the view wins."
    })
}

/// What a feature's field reads as: `None` when it is absent or empty, else
/// the colour as `#rrggbb` or why it is not one.
pub fn field_colour(params: &serde_json::Value, env: &Env) -> Option<Result<String, String>> {
    let value = params.get(PARAM)?;
    let number = match value {
        serde_json::Value::Null => return None,
        serde_json::Value::String(text) if text.trim().is_empty() => return None,
        serde_json::Value::String(text) => {
            let text = text.trim();
            if let Some(hex) = text.strip_prefix('#') {
                return Some(literal(hex));
            }
            match env.eval(text) {
                Ok(number) => number,
                Err(error) => return Some(Err(format!("colour: {error}"))),
            }
        }
        serde_json::Value::Number(number) => number.as_f64().unwrap_or(f64::NAN),
        other => return Some(Err(format!("colour: {other} is not a colour; write #RRGGBB or rgb(r, g, b)"))),
    };
    Some(packed(number))
}

fn literal(hex: &str) -> Result<String, String> {
    if hex.len() == 6 && hex.chars().all(|c| c.is_ascii_hexdigit()) {
        Ok(format!("#{}", hex.to_ascii_lowercase()))
    } else {
        Err(format!("colour: #{hex} is not a colour; write #RRGGBB (six hex digits)"))
    }
}

fn packed(number: f64) -> Result<String, String> {
    if number.is_finite() && number >= 0.0 && number <= f64::from(0xFF_FFFFu32) && number.fract() == 0.0 {
        Ok(format!("#{:06x}", number as u32))
    } else {
        Err(format!("colour: {number} is not a colour; write #RRGGBB or rgb(r, g, b) with each component 0 to 255"))
    }
}

thread_local! {
    /// entity name -> `#rrggbb`, from the last run's Colour fields.
    static FIELD_COLOURS: RefCell<HashMap<String, String>> = RefCell::new(HashMap::new());
}

/// Every entity a Colour field colours, from the last run, as
/// `[(name, #rrggbb)]`. Read runner-side, as the metadata colours are.
pub fn scene_field_colours() -> Vec<(String, String)> {
    FIELD_COLOURS.with(|map| map.borrow().iter().map(|(name, colour)| (name.clone(), colour.clone())).collect())
}

/// The run's tail: read every feature's field, put a field that is not a colour
/// on the feature as its error, and publish what each field colours (see the
/// module doc). Rebuilt from scratch every run, so a cleared field or a fixed
/// expression takes effect without a rerun.
pub(crate) fn finish_history_run(request: &HistoryRequest, env: &Env, results: &mut [FeatureResult]) {
    let out = field_colour_map(request, env, results);
    FIELD_COLOURS.with(|map| *map.borrow_mut() = out);
}

/// What every feature's field colours in a run, by entity name (see the module
/// doc), with a field that is not a colour put on its feature as its error.
pub(crate) fn field_colour_map(request: &HistoryRequest, env: &Env, results: &mut [FeatureResult]) -> HashMap<String, String> {
    let ids: Vec<String> = results.iter().map(|result| result.id.clone()).collect();
    let mut colours: HashMap<&str, String> = HashMap::new();
    for ((descriptor, result), id) in request.features.iter().zip(results.iter_mut()).zip(&ids) {
        if !takes_colour(&descriptor.feature_type) {
            continue;
        }
        match field_colour(&descriptor.input_params, env) {
            None => {}
            Some(Ok(colour)) => {
                colours.insert(id.as_str(), colour);
            }
            Some(Err(error)) => match &mut result.error {
                Some(existing) => existing.push_str(&format!("; {error}")),
                None => result.error = Some(error),
            },
        }
    }
    let mut out: HashMap<String, String> = HashMap::new();
    if colours.is_empty() {
        return out;
    }
    // The FIRST feature (timeline order) to emit a name made it: a later
    // feature re-emitting the same face on the same body (a union, a fillet
    // elsewhere) does not take it over. A face ends up on the LAST body that
    // carried it.
    let mut makers: HashMap<&str, &str> = HashMap::new();
    let mut namers: HashMap<&str, &str> = HashMap::new();
    let mut carriers: HashMap<&str, &str> = HashMap::new();
    for (id, result) in ids.iter().zip(results.iter()) {
        for added in &result.added {
            makers.entry(added.name.as_str()).or_insert(id.as_str());
            for (_, name) in added.face_names.iter().chain(added.edge_names.iter()) {
                namers.entry(name.as_str()).or_insert(id.as_str());
                carriers.insert(name.as_str(), added.name.as_str());
            }
        }
    }
    let solid_field = |solid: &str| -> Option<&str> {
        let mut name = solid.to_string();
        for _ in 0..16 {
            if let Some(maker) = makers.get(name.as_str()).filter(|maker| colours.contains_key(**maker)) {
                return Some(maker);
            }
            if let Some(id) = named_after(&name, &colours) {
                return Some(id);
            }
            name = super::scene_metadata::copy_source_of(&name)?.0;
        }
        None
    };
    // A body takes its maker's field, else the field of the feature it is
    // named after; a copy shows its source's through the view's own copy
    // map, never from here (a colour picked on the source must reach it).
    for solid in makers.keys() {
        if let Some(id) = makers.get(solid).filter(|maker| colours.contains_key(**maker)).copied().or_else(|| named_after(solid, &colours)) {
            out.insert(solid.to_string(), colours[id].clone());
        }
    }
    // A face takes its namer's field only where it lands on a body whose
    // colour comes from another feature (a marker disc unioned into the
    // body, a cut tool's walls): on its own feature's body it shows the
    // body's colour, so a colour picked on the body reaches it.
    for (face, namer) in namers {
        let Some(colour) = colours.get(namer) else { continue };
        let carrier = carriers.get(face).copied().unwrap_or("");
        if solid_field(carrier) != Some(namer) {
            out.insert(face.to_string(), colour.clone());
        }
    }
    out
}

/// A part's field colours, baked into its snapshot records (the isolated
/// run's store) so a component shows them as the part does: every entity a
/// field colours, and every copy solid whose source (through copies of
/// copies) a field colours, unless the entity, or a source on the way, has a
/// colour of its own in the store or in the part's saved `metadata`. The
/// component stamps them as the part's colours (`partColor`), below a colour
/// set on the instance.
pub(crate) fn stamp_part_field_colours(
    fields: &HashMap<String, String>,
    members: &[String],
    saved: &std::collections::HashSet<String>,
) {
    use super::scene_metadata;
    // Every decision reads the store as the run left it; the stamps go in
    // after, so a field colour stamped on a source is never read as a colour
    // of its own that stops its copies taking the field.
    let own = |name: &str| saved.contains(name) || scene_metadata::own_record(name).is_some_and(|record| record.contains_key("color"));
    let stamp = |name: &str, colour: &str| {
        let mut record = scene_metadata::own_record(name).unwrap_or_default();
        record.insert("color".into(), serde_json::Value::String(colour.to_string()));
        scene_metadata::set_record(name, record);
    };
    let mut stamps: Vec<(String, String)> = fields.iter().filter(|(name, _)| !own(name)).map(|(n, c)| (n.clone(), c.clone())).collect();
    for member in members {
        if own(member) || fields.contains_key(member) {
            continue;
        }
        let mut name = member.clone();
        for _ in 0..16 {
            let Some((source, _)) = scene_metadata::copy_source_of(&name) else { break };
            if own(&source) {
                break;
            }
            if let Some(colour) = fields.get(&source) {
                stamps.push((member.clone(), colour.clone()));
                break;
            }
            name = source;
        }
    }
    for (name, colour) in stamps {
        stamp(&name, &colour);
    }
}

/// The feature with a field that `solid` is named after: its id exactly, or
/// the id followed by `:` or `_` (`E17::UNION`, `Left1_XFORM31`; `E1` never
/// claims `E10`), the longest such id.
fn named_after<'a>(solid: &str, colours: &HashMap<&'a str, String>) -> Option<&'a str> {
    colours
        .keys()
        .filter(|id| solid == **id || solid.strip_prefix(**id).is_some_and(|rest| rest.starts_with(':') || rest.starts_with('_')))
        .max_by_key(|id| id.len())
        .copied()
}
