//! A bounded XML reader for an SVG drawing: the element tree with its
//! attributes. Text and CDATA are passed over (a drawing's outlines are all
//! in attributes). Written from the public XML 1.0 specification.
//!
//! A DOCTYPE's internal entities are expanded in attribute values, to a
//! bounded size; nothing outside the file is ever read: an external DTD is
//! passed over, and a reference to an external or parameter entity refuses
//! the file by name. Nesting depth and element count are bounded too.

use std::collections::HashMap;

/// Deepest nesting read.
const MAX_DEPTH: usize = 256;
/// Most elements read.
const MAX_ELEMENTS: usize = 1_000_000;
/// The most bytes entity expansion may add, over the whole file.
const MAX_EXPANSION: usize = 1 << 20;

/// One element: its name as written (`prefix:local` or `local`), its
/// attributes in order, and its child elements.
#[derive(Debug)]
pub(super) struct Element {
    pub name: String,
    pub attributes: Vec<(String, String)>,
    pub children: Vec<Element>,
}

impl Element {
    pub fn attribute(&self, name: &str) -> Option<&str> {
        self.attributes.iter().find(|(n, _)| n == name).map(|(_, v)| v.as_str())
    }

    /// The local name of an element in no namespace prefix or the `svg`
    /// prefix; `None` for an element of another vocabulary.
    pub fn svg_name(&self) -> Option<&str> {
        match self.name.split_once(':') {
            None => Some(&self.name),
            Some(("svg", local)) => Some(local),
            Some(_) => None,
        }
    }
}

/// A DOCTYPE entity: its replacement text, or `None` for an external one.
type Entities = HashMap<String, Option<String>>;

struct Reader<'a> {
    text: &'a str,
    at: usize,
    entities: Entities,
    elements: usize,
    /// Bytes entity expansion has made so far.
    expanded: usize,
}

/// The root element of an XML document.
pub(super) fn parse(text: &str) -> Result<Element, String> {
    let text = text.strip_prefix('\u{feff}').unwrap_or(text);
    let mut r = Reader { text, at: 0, entities: HashMap::new(), elements: 0, expanded: 0 };
    loop {
        r.skip_space();
        if r.rest().starts_with("<?") {
            r.skip_past("?>", "a processing instruction is never closed")?;
        } else if r.rest().starts_with("<!--") {
            r.skip_past("-->", "a comment is never closed")?;
        } else if r.rest().starts_with("<!DOCTYPE") {
            r.doctype()?;
        } else if r.rest().starts_with('<') {
            break;
        } else {
            return Err("the file is not an XML document".into());
        }
    }
    r.element(0)
}

impl Reader<'_> {
    fn rest(&self) -> &str {
        &self.text[self.at..]
    }

    fn skip_space(&mut self) {
        let rest = self.rest();
        self.at += rest.len() - rest.trim_start().len();
    }

    fn skip_past(&mut self, end: &str, error: &str) -> Result<(), String> {
        match self.rest().find(end) {
            Some(k) => {
                self.at += k + end.len();
                Ok(())
            }
            None => Err(error.into()),
        }
    }

    fn name(&mut self) -> Result<String, String> {
        let rest = self.rest();
        let len = rest.find(|c: char| c.is_whitespace() || "/>=\"'[;%".contains(c)).unwrap_or(rest.len());
        if len == 0 {
            return Err("an XML name is missing".into());
        }
        let name = rest[..len].to_string();
        self.at += len;
        Ok(name)
    }

    fn quoted(&mut self) -> Result<&str, String> {
        let rest = self.rest();
        let quote = rest.chars().next().filter(|c| *c == '"' || *c == '\'').ok_or("a value must be quoted")?;
        let end = rest[1..].find(quote).ok_or("a quoted value is never closed")?;
        self.at += end + 2;
        Ok(&self.text[self.at - end - 1..self.at - 1])
    }

    /// `<!DOCTYPE name ExternalID? [internal subset]? >`: the internal
    /// subset's general entities are kept; an external DTD is not read.
    fn doctype(&mut self) -> Result<(), String> {
        self.at += "<!DOCTYPE".len();
        loop {
            self.skip_space();
            let rest = self.rest();
            if rest.starts_with('>') {
                self.at += 1;
                return Ok(());
            }
            if rest.starts_with('[') {
                self.at += 1;
                self.internal_subset()?;
            } else if rest.starts_with('"') || rest.starts_with('\'') {
                self.quoted()?;
            } else if rest.is_empty() {
                return Err("a DOCTYPE is never closed".into());
            } else {
                self.name()?;
            }
        }
    }

    fn internal_subset(&mut self) -> Result<(), String> {
        loop {
            self.skip_space();
            let rest = self.rest();
            if rest.starts_with(']') {
                self.at += 1;
                return Ok(());
            }
            if rest.starts_with("<!--") {
                self.skip_past("-->", "a comment is never closed")?;
            } else if rest.starts_with("<?") {
                self.skip_past("?>", "a processing instruction is never closed")?;
            } else if rest.starts_with("<!ENTITY") {
                self.at += "<!ENTITY".len();
                self.skip_space();
                if self.rest().starts_with('%') {
                    return Err("the DOCTYPE declares a parameter entity, which is not read".into());
                }
                let name = self.name()?;
                self.skip_space();
                let value = if self.rest().starts_with('"') || self.rest().starts_with('\'') {
                    Some(self.quoted()?.to_string())
                } else {
                    // SYSTEM or PUBLIC: an external entity, never fetched.
                    None
                };
                self.skip_past(">", "an entity declaration is never closed")?;
                self.entities.entry(name).or_insert(value);
            } else if rest.starts_with("<!") {
                // ELEMENT, ATTLIST, NOTATION: nothing a drawing needs.
                self.at += 2;
                while !self.rest().starts_with('>') {
                    if self.rest().is_empty() {
                        return Err("a DOCTYPE declaration is never closed".into());
                    }
                    if self.rest().starts_with('"') || self.rest().starts_with('\'') {
                        self.quoted()?;
                    } else {
                        self.at += self.rest().chars().next().map_or(1, char::len_utf8);
                    }
                }
                self.at += 1;
            } else if rest.starts_with('%') {
                return Err("the DOCTYPE refers to a parameter entity, which is not read".into());
            } else {
                return Err("the DOCTYPE's internal subset is not read".into());
            }
        }
    }

    fn element(&mut self, depth: usize) -> Result<Element, String> {
        if depth >= MAX_DEPTH {
            return Err(format!("elements nest deeper than {MAX_DEPTH}"));
        }
        self.elements += 1;
        if self.elements > MAX_ELEMENTS {
            return Err(format!("the file holds more than {MAX_ELEMENTS} elements"));
        }
        self.at += 1; // '<'
        let name = self.name()?;
        let mut attributes = Vec::new();
        loop {
            self.skip_space();
            let rest = self.rest();
            if rest.starts_with("/>") {
                self.at += 2;
                return Ok(Element { name, attributes, children: Vec::new() });
            }
            if rest.starts_with('>') {
                self.at += 1;
                break;
            }
            let attribute = self.name()?;
            self.skip_space();
            if !self.rest().starts_with('=') {
                return Err(format!("attribute '{attribute}' of <{name}> has no value"));
            }
            self.at += 1;
            self.skip_space();
            let raw = self.quoted()?.to_string();
            let value = self.expand(&raw, 0)?;
            if value.len() > raw.len() {
                self.expanded += value.len() - raw.len();
                if self.expanded > MAX_EXPANSION {
                    return Err(format!("entity expansion passes {MAX_EXPANSION} bytes"));
                }
            }
            let value = value.replace(['\t', '\n', '\r'], " ");
            attributes.push((attribute, value));
        }
        let mut children = Vec::new();
        loop {
            let Some(k) = self.rest().find('<') else {
                return Err(format!("<{name}> is never closed"));
            };
            self.at += k;
            let rest = self.rest();
            if rest.starts_with("</") {
                self.at += 2;
                let end = self.name()?;
                if end != name {
                    return Err(format!("</{end}> closes <{name}>"));
                }
                self.skip_space();
                if !self.rest().starts_with('>') {
                    return Err(format!("</{end}> is not closed"));
                }
                self.at += 1;
                return Ok(Element { name, attributes, children });
            } else if rest.starts_with("<!--") {
                self.skip_past("-->", "a comment is never closed")?;
            } else if rest.starts_with("<![CDATA[") {
                self.skip_past("]]>", "a CDATA section is never closed")?;
            } else if rest.starts_with("<?") {
                self.skip_past("?>", "a processing instruction is never closed")?;
            } else if rest.starts_with("<!") {
                return Err("a declaration stands inside an element".into());
            } else {
                children.push(self.element(depth + 1)?);
            }
        }
    }

    /// An attribute value with its references replaced: the predefined
    /// entities, character references, and the DOCTYPE's internal entities
    /// (themselves expanded, to a bounded size).
    fn expand(&self, raw: &str, depth: usize) -> Result<String, String> {
        if !raw.contains('&') {
            return Ok(raw.to_string());
        }
        if depth > 16 {
            return Err("entities refer to one another more than 16 deep".into());
        }
        let mut out = String::new();
        let mut rest = raw;
        while let Some(k) = rest.find('&') {
            out.push_str(&rest[..k]);
            let tail = &rest[k + 1..];
            let end = tail.find(';').ok_or("an entity reference is not closed by ';'")?;
            let name = &tail[..end];
            match name {
                "amp" => out.push('&'),
                "lt" => out.push('<'),
                "gt" => out.push('>'),
                "quot" => out.push('"'),
                "apos" => out.push('\''),
                _ if name.starts_with('#') => {
                    let code = match name.strip_prefix("#x") {
                        Some(hex) => u32::from_str_radix(hex, 16).ok(),
                        None => name[1..].parse().ok(),
                    };
                    out.push(code.and_then(char::from_u32).ok_or_else(|| format!("'&{name};' is not a character"))?);
                }
                _ => match self.entities.get(name) {
                    Some(Some(value)) => out.push_str(&self.expand(value, depth + 1)?),
                    Some(None) => return Err(format!("'&{name};' is an external entity, which is not read")),
                    None => return Err(format!("'&{name};' is not declared")),
                },
            }
            if out.len() > MAX_EXPANSION {
                return Err(format!("entity expansion passes {MAX_EXPANSION} bytes"));
            }
            rest = &tail[end + 1..];
        }
        out.push_str(rest);
        Ok(out)
    }
}
