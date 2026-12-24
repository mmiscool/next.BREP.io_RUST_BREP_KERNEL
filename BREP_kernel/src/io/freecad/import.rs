//! What a document shows, as bodies where they stand.

use super::document::{objects, turned, visibility, Holds, Link, Object};
use super::DOCUMENT;
use crate::opencascade_brep::{import_opencascade_brep, Affine};
use crate::three_mf::zip::ZipArchive;
use crate::topology::{BodyKind, BrepSolid};
use rustc_hash::{FxHashMap as HashMap, FxHashSet as HashSet};

/// Several files may belong to one object, and a document has thousands.
const MOST_FILES: usize = 65_534;
/// The largest file of the package that is read.
const MOST_BYTES: usize = 1 << 30;
/// Links to links, and containers in containers.
const DEEPEST: usize = 64;
/// Copies in one array, and bodies in all.
const MOST_BODIES: usize = 100_000;
/// Objects shown, each time one is: links to links multiply.
const MOST_SHOWN: usize = 1_000_000;

/// The bodies a document shows.
pub struct FcstdImport {
    /// In document order, each with its object's label. An object of several
    /// bodies, and copies of one, repeat it.
    pub bodies: Vec<(String, BrepSolid)>,
    /// What the document shows that was not read: a sentence each.
    pub left_out: Vec<String>,
}

/// Read a FreeCAD document. Every visible object comes in as its final shape;
/// one that cannot is left out and said so, and a document of which nothing
/// can is an error.
pub fn import_fcstd(bytes: &[u8]) -> Result<FcstdImport, String> {
    read(bytes).map_err(|e| format!("fcstd_import: {e}"))
}

fn read(bytes: &[u8]) -> Result<FcstdImport, String> {
    let zip = ZipArchive::open_up_to(bytes, MOST_FILES).map_err(|e| format!("not a FreeCAD document: {e}"))?;
    let text = |name: &str| -> Result<Option<String>, String> {
        let Some(entry) = zip.find(name) else { return Ok(None) };
        let bytes = zip.read(entry, MOST_BYTES).map_err(|e| e.to_string())?;
        String::from_utf8(bytes).map(Some).map_err(|_| format!("{name} is not UTF-8"))
    };
    let xml = text(DOCUMENT)?.ok_or("not a FreeCAD document: it has no Document.xml")?;
    let mut objects = objects(&xml).map_err(|e| format!("{DOCUMENT}: {e}"))?;
    if objects.iter().any(|o| o.visible.is_none()) {
        let shown = match text("GuiDocument.xml")? {
            Some(xml) => visibility(&xml).map_err(|e| format!("GuiDocument.xml: {e}"))?,
            None => HashMap::default(),
        };
        for object in objects.iter_mut().filter(|o| o.visible.is_none()) {
            object.visible = Some(shown.get(&object.name).copied().unwrap_or(true));
        }
    }
    let mut walk = Walk {
        zip: &zip,
        index: objects.iter().map(|o| (o.name.as_str(), o)).collect(),
        shapes: HashMap::default(),
        shown: 0,
        out: FcstdImport { bodies: Vec::new(), left_out: Vec::new() },
    };
    let held: HashSet<&str> = objects
        .iter()
        .flat_map(|o| o.members.iter().filter(|_| o.holds != Holds::Nothing).chain(o.link.iter().flat_map(|l| &l.elements)))
        .map(String::as_str)
        .collect();
    let mut seen = HashSet::default();
    for object in objects.iter().filter(|o| !held.contains(o.name.as_str())) {
        walk.member(object, &Affine::IDENTITY, &mut seen, 0)?;
    }
    if walk.out.bodies.is_empty() {
        return Err(match walk.out.left_out.as_slice() {
            [] => "the document shows no solid or surface".into(),
            reasons => format!("nothing in the document could be read: {}", reasons.join("; ")),
        });
    }
    Ok(walk.out)
}

struct Walk<'a> {
    zip: &'a ZipArchive<'a>,
    index: HashMap<&'a str, &'a Object>,
    /// The bodies of each shape file, read once.
    shapes: HashMap<&'a str, Result<Vec<BrepSolid>, String>>,
    shown: usize,
    out: FcstdImport,
}

impl<'a> Walk<'a> {
    /// What stands in `frame` as itself. `seen` holds what the enclosing
    /// container has shown: it lists the members of its folders as its own.
    fn member(&mut self, object: &'a Object, frame: &Affine, seen: &mut HashSet<&'a str>, depth: usize) -> Result<(), String> {
        if !seen.insert(&object.name) {
            return Ok(());
        }
        if object.holds == Holds::Group && object.shape.is_none() {
            for member in self.named(&object.members) {
                self.member(member, frame, seen, depth)?;
            }
            return Ok(());
        }
        if object.visible == Some(false) {
            return Ok(());
        }
        self.show(object, frame, true, &object.label, depth)
    }

    fn named(&self, names: &'a [String]) -> Vec<&'a Object> {
        names.iter().filter_map(|n| self.index.get(n.as_str()).copied()).collect()
    }

    /// Those of `names` that `object`, which lists them, shows.
    fn shown(&self, object: &Object, names: &'a [String]) -> Vec<&'a Object> {
        let shown = names.iter().enumerate().filter(|(k, _)| object.shows(*k));
        shown.filter_map(|(_, n)| self.index.get(n.as_str()).copied()).collect()
    }

    /// Show an object in `frame`: where it stands there, or, for a link that
    /// puts it elsewhere, without its own placement.
    fn show(&mut self, object: &'a Object, frame: &Affine, own: bool, label: &str, depth: usize) -> Result<(), String> {
        if depth > DEEPEST {
            return Err(format!("{:?} is nested or linked more than {DEEPEST} deep", object.label));
        }
        self.shown += 1;
        if self.shown > MOST_SHOWN {
            return Err(format!("the document shows its objects more than {MOST_SHOWN} times"));
        }
        let placement = object.placement.unwrap_or(Affine::IDENTITY);
        if let Some(link) = &object.link {
            let at = if own { frame.after(&placement) } else { *frame };
            return self.link(object, link, &at, label, depth);
        }
        if let Some(file) = object.shape.as_deref() {
            // The file has the object's own placement in it.
            let at = if own { *frame } else { frame.after(&placement.inverse().ok_or("a placement has no inverse")?) };
            if !file.is_empty() {
                self.place(object, file, &at, label)?;
            }
            return Ok(());
        }
        match object.holds {
            Holds::Nothing if object.mesh => self.leave_out(object, "is a mesh"),
            Holds::Nothing => {}
            Holds::Links => {
                let at = if own { frame.after(&placement) } else { *frame };
                for member in self.shown(object, &object.members) {
                    self.show(member, &at, true, &member.label, depth + 1)?;
                }
            }
            Holds::Group | Holds::Container => {
                let at = if own { frame.after(&placement) } else { *frame };
                let mut seen = HashSet::default();
                for member in self.named(&object.members) {
                    self.member(member, &at, &mut seen, depth + 1)?;
                }
            }
        }
        Ok(())
    }

    /// Show what a link standing at `at` links to.
    fn link(&mut self, object: &'a Object, link: &'a Link, at: &Affine, label: &str, depth: usize) -> Result<(), String> {
        if !link.file.is_empty() {
            self.leave_out(object, &format!("links to {:?} in another document, {:?}", link.target, link.file));
            return Ok(());
        }
        if !link.sub.is_empty() {
            self.leave_out(object, "links to a part of an object");
            return Ok(());
        }
        let Some(&target) = self.index.get(link.target.as_str()) else {
            self.leave_out(object, &format!("links to {:?}, which the document does not have", link.target));
            return Ok(());
        };
        let at = at.after(&scaling(link.scale));
        if link.count == 0 {
            return self.show(target, &at, link.follows, label, depth + 1);
        }
        for element in self.shown(object, &link.elements) {
            self.show(element, &at, true, &element.label, depth + 1)?;
        }
        if !link.elements.is_empty() {
            return Ok(());
        }
        if link.count > MOST_BODIES {
            return Err(format!("{:?} is an array of {} copies", object.label, link.count));
        }
        let placements = self.numbers::<7>(&link.placements)?;
        let scales = self.numbers::<3>(&link.scales)?;
        for k in (0..link.count).filter(|&k| object.shows(k)) {
            let stands = placements.get(k).map_or(Affine::IDENTITY, |&[x, y, z, a, b, c, d]| turned([a, b, c, d], [x, y, z]));
            let copy = at.after(&stands).after(&scaling(scales.get(k).copied().unwrap_or([1.0; 3])));
            self.show(target, &copy, link.follows, label, depth + 1)?;
        }
        Ok(())
    }

    /// A list file of the package: a count, then `N` doubles each.
    fn numbers<const N: usize>(&self, file: &str) -> Result<Vec<[f64; N]>, String> {
        let Some(entry) = self.zip.find(file).filter(|_| !file.is_empty()) else { return Ok(Vec::new()) };
        let bytes = self.zip.read(entry, MOST_BYTES).map_err(|e| e.to_string())?;
        let (head, rest) = bytes.split_first_chunk::<4>().ok_or_else(|| format!("{file} is too short"))?;
        if rest.len() as u64 != u64::from(u32::from_le_bytes(*head)) * (N * 8) as u64 {
            return Err(format!("{file} does not hold the {} entries it counts", u32::from_le_bytes(*head)));
        }
        let mut values = rest.chunks_exact(8).map(|b| f64::from_le_bytes([b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]]));
        Ok((0..rest.len() / (N * 8)).map(|_| std::array::from_fn(|_| values.next().unwrap_or(0.0))).collect())
    }

    fn place(&mut self, object: &'a Object, file: &'a str, at: &Affine, label: &str) -> Result<(), String> {
        let zip = self.zip;
        let found = self.shapes.entry(file).or_insert_with(|| shape(zip, file));
        let placed: Result<Vec<BrepSolid>, String> = match found {
            Err(e) => Err(e.clone()),
            Ok(solids) => solids.iter().map(|s| moved(s, at)).collect(),
        };
        match placed {
            Err(e) => self.leave_out(object, &format!("could not be read: {e}")),
            Ok(solids) => {
                let empty = solids.is_empty();
                let bodies: Vec<BrepSolid> = solids.into_iter().filter(|s| s.kind != BodyKind::Wire).collect();
                if bodies.is_empty() && !empty {
                    self.leave_out(object, "is made of curves alone");
                }
                self.out.bodies.extend(bodies.into_iter().map(|s| (label.to_string(), s)));
                if self.out.bodies.len() > MOST_BODIES {
                    return Err(format!("the document shows more than {MOST_BODIES} bodies"));
                }
            }
        }
        Ok(())
    }

    fn leave_out(&mut self, object: &Object, why: &str) {
        let line = format!("{:?} {why}", object.label);
        if !self.out.left_out.contains(&line) {
            self.out.left_out.push(line);
        }
    }
}

fn shape(zip: &ZipArchive, file: &str) -> Result<Vec<BrepSolid>, String> {
    let entry = zip.find(file).ok_or_else(|| format!("the document has no file {file:?}"))?;
    let bytes = zip.read(entry, MOST_BYTES).map_err(|e| e.to_string())?;
    // An object whose shape is null has an empty file.
    if bytes.is_empty() {
        return Ok(Vec::new());
    }
    if crate::opencascade_brep::is_opencascade_brep_binary(&bytes) {
        return Err("its shape is saved in binary, which is not read; save the document without binary shapes".into());
    }
    let text = String::from_utf8(bytes).map_err(|_| format!("{file} is not text"))?;
    import_opencascade_brep(&text)
}

fn scaling([x, y, z]: [f64; 3]) -> Affine {
    Affine([[x, 0.0, 0.0, 0.0], [0.0, y, 0.0, 0.0], [0.0, 0.0, z, 0.0]])
}

fn moved(solid: &BrepSolid, at: &Affine) -> Result<BrepSolid, String> {
    if at.0 == Affine::IDENTITY.0 {
        return Ok(solid.clone());
    }
    let [a, b, c] = at.0;
    let rows = [a, b, c, [0.0, 0.0, 0.0, 1.0]];
    let transform = crate::AffineTransform::new(std::array::from_fn(|k| rows[k / 4][k % 4]))?;
    crate::transform_brep(solid, transform, at.determinant() < 0.0)
}
