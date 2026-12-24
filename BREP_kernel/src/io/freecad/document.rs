//! `Document.xml`: the objects of a document and the properties that say what
//! is shown where.

use crate::opencascade_brep::Affine;
use crate::three_mf::xml::{Event, StartTag, XmlReader};
use rustc_hash::FxHashMap as HashMap;

#[derive(Debug, Default)]
pub(super) struct Object {
    /// The document's own key for it, and the name its user gave it.
    pub name: String,
    pub label: String,
    /// `None` in a document that keeps it in `GuiDocument.xml`.
    pub visible: Option<bool>,
    pub placement: Option<Affine>,
    /// The package's file of its shape; empty when the shape is.
    pub shape: Option<String>,
    pub mesh: bool,
    pub holds: Holds,
    pub members: Vec<String>,
    /// Which of the copies or members it lists itself are shown: a digit
    /// each, the last one's first.
    pub shown: String,
    pub link: Option<Link>,
}

/// What an object is to the members it lists.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(super) enum Holds {
    #[default]
    Nothing,
    /// A folder: neither places nor hides them.
    Group,
    /// Places them, and hides them with itself.
    Container,
    /// A container that says itself which of them are shown.
    Links,
}

impl Object {
    /// Whether it shows the `k`th copy or member it lists.
    pub fn shows(&self, k: usize) -> bool {
        self.shown.bytes().rev().nth(k) != Some(b'0')
    }
}

/// An object that shows another one.
#[derive(Debug, Default)]
pub(super) struct Link {
    pub target: String,
    /// The file the target is in, when it is another one.
    pub file: String,
    /// The part of the target it shows, when not the whole.
    pub sub: String,
    /// Whether it stands relative to the target's own placement.
    pub follows: bool,
    pub scale: [f64; 3],
    /// Copies: their number, and the objects that stand for them, or else the
    /// package's files of their placements and scales.
    pub count: usize,
    pub elements: Vec<String>,
    pub placements: String,
    pub scales: String,
}

/// A property's value: its elements in order, nesting dropped.
type Value = Vec<StartTag>;

/// The objects of `Document.xml`, in file order.
pub(super) fn objects(text: &str) -> Result<Vec<Object>, String> {
    let mut out = Vec::new();
    let mut kinds = HashMap::default();
    each_owner(text, "Object", |tag, properties, extensions| {
        let name = tag.attribute("name").unwrap_or_default().to_string();
        // Listed first with its type alone, then again with its properties.
        if let Some(kind) = tag.attribute("type") {
            kinds.insert(name, kind.to_string());
            return Ok(());
        }
        let kind = kinds.get(&name).map_or("", String::as_str);
        out.push(object(name, kind, &properties, &extensions)?);
        Ok(())
    })?;
    Ok(out)
}

/// The visibility `GuiDocument.xml` gives each object, by name.
pub(super) fn visibility(text: &str) -> Result<HashMap<String, bool>, String> {
    let mut out = HashMap::default();
    each_owner(text, "ViewProvider", |tag, properties, _| {
        if let (Some(name), Some(shown)) = (tag.attribute("name"), properties.get("Visibility").and_then(truth)) {
            out.insert(name.to_string(), shown);
        }
        Ok(())
    })?;
    Ok(out)
}

/// Call `each` with every element named `owner`, its properties and the types
/// of its extensions.
fn each_owner(
    text: &str,
    owner: &str,
    mut each: impl FnMut(&StartTag, HashMap<String, Value>, Vec<String>) -> Result<(), String>,
) -> Result<(), String> {
    let mut xml = XmlReader::new(text);
    let mut next = || xml.next().map_err(|e| format!("{}, at byte {}", e.message, e.offset));
    let mut open: Option<(StartTag, HashMap<String, Value>, Vec<String>)> = None;
    let mut property: Option<(String, Value)> = None;
    loop {
        match next()? {
            Event::Eof => return Ok(()),
            Event::Start(tag) => {
                let Some((_, _, extensions)) = &mut open else {
                    if tag.name == owner {
                        if tag.empty {
                            each(&tag, HashMap::default(), Vec::new())?;
                        } else {
                            open = Some((tag, HashMap::default(), Vec::new()));
                        }
                    }
                    continue;
                };
                if let Some((_, value)) = &mut property {
                    value.push(tag);
                } else if tag.name == "Property" && !tag.empty {
                    property = Some((tag.attribute("name").unwrap_or_default().to_string(), Vec::new()));
                } else if tag.name == "Extension" {
                    extensions.extend(tag.attribute("type").map(str::to_string));
                }
            }
            Event::End { name } => {
                if name == "Property" {
                    if let (Some((key, value)), Some((_, properties, _))) = (property.take(), &mut open) {
                        properties.insert(key, value);
                    }
                } else if name == owner && property.is_none() {
                    if let Some((tag, properties, extensions)) = open.take() {
                        each(&tag, properties, extensions)?;
                    }
                }
            }
        }
    }
}

fn object(name: String, kind: &str, properties: &HashMap<String, Value>, extensions: &[String]) -> Result<Object, String> {
    let failed = |e: String| format!("object {name}: {e}");
    let first = |key: &str| properties.get(key).and_then(|v| v.first());
    let given = |key: &str, attribute: &str| first(key).and_then(|t| t.attribute(attribute)).unwrap_or_default().to_string();
    let label = given("Label", "value");
    let extends = |what: &str| extensions.iter().any(|e| e.starts_with(what));
    let holds = if extends("App::OriginGroupExtension") || extends("App::GeoFeatureGroupExtension") || kind == "App::Part" || kind == "PartDesign::Body" {
        Holds::Container
    } else if extends("App::GroupExtension") || kind == "App::DocumentObjectGroup" {
        Holds::Group
    } else {
        Holds::Nothing
    };
    let elements = names(properties.get("ElementList"));
    let target = given("LinkedObject", "name");
    let mut object = Object {
        label: if label.trim().is_empty() { name.clone() } else { label },
        visible: properties.get("Visibility").and_then(truth),
        // A link has both, and stands at its own.
        placement: first("LinkPlacement").or_else(|| first("Placement")).map(placement).transpose().map_err(failed)?,
        shape: first("Shape").filter(|t| t.name == "Part").map(|t| t.attribute("file").unwrap_or_default().to_string()),
        mesh: first("Mesh").is_some_and(|t| t.name == "Mesh"),
        holds,
        members: names(properties.get("Group")),
        shown: given("VisibilityList", "value"),
        ..Object::default()
    };
    if !target.is_empty() {
        let scale = match first("ScaleVector") {
            Some(tag) => [number(tag, "valueX")?, number(tag, "valueY")?, number(tag, "valueZ")?],
            None => [first("Scale").map_or(Ok(1.0), |t| number(t, "value"))?; 3],
        };
        object.link = Some(Link {
            target,
            file: given("LinkedObject", "file"),
            sub: given("LinkedObject", "sub"),
            follows: properties.get("LinkTransform").and_then(truth).unwrap_or(false),
            scale,
            count: given("ElementCount", "value").parse().unwrap_or(0),
            elements,
            placements: given("PlacementList", "file"),
            scales: given("ScaleList", "file"),
        });
    } else if !elements.is_empty() {
        object.holds = Holds::Links;
        object.members = elements;
    }
    object.name = name;
    Ok(object)
}

fn names(value: Option<&Value>) -> Vec<String> {
    value.into_iter().flatten().filter(|t| t.name == "Link").filter_map(|t| t.attribute("value")).map(str::to_string).collect()
}

fn truth(value: &Value) -> Option<bool> {
    value.first()?.attribute("value").map(|v| v == "true")
}

fn number(tag: &StartTag, name: &str) -> Result<f64, String> {
    let text = tag.attribute(name).ok_or_else(|| format!("<{}> has no {name}", tag.name))?;
    text.parse().ok().filter(|v: &f64| v.is_finite()).ok_or_else(|| format!("<{}> has {name} {text:?}, not a number", tag.name))
}

fn placement(tag: &StartTag) -> Result<Affine, String> {
    let n = |name| number(tag, name);
    Ok(turned([n("Q0")?, n("Q1")?, n("Q2")?, n("Q3")?], [n("Px")?, n("Py")?, n("Pz")?]))
}

/// The rotation of a quaternion (x, y, z, w), then a move.
pub(super) fn turned(q: [f64; 4], p: [f64; 3]) -> Affine {
    let size = q.iter().map(|c| c * c).sum::<f64>().sqrt();
    let [x, y, z, w] = if size > 0.0 { q.map(|c| c / size) } else { [0.0, 0.0, 0.0, 1.0] };
    Affine([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w), p[0]],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w), p[1]],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y), p[2]],
    ])
}
