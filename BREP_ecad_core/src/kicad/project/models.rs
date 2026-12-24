//! A KiCad footprint's 3D model read for the part it places. The model's file
//! is found and read by the host, which has the files; what the model carries
//! that a part does not is named once in a counted warning, never refused: the
//! footprint imports with its pads either way.

use super::super::Expr;
use crate::board::{EmbeddedRef, Model};
use std::collections::{BTreeMap, BTreeSet};

/// The prefix KiCad gives a model kept inside the board file.
pub const EMBEDDED_PREFIX: &str = "kicad-embed://";

/// What the 3D models of an import leave behind, by part, and the data of
/// the files its footprints keep inside the board file.
#[derive(Default)]
pub(super) struct ModelWarnings {
    /// Embedded file data by checksum, for [`crate::board::Board::embedded_files`].
    pub(super) store: BTreeMap<String, String>,
    /// Checksums of files footprints name without their data, with each
    /// footprint file naming it ("J1 'part.step'"), to be found in the board's own.
    wanted: BTreeMap<String, BTreeSet<String>>,
    /// Checksums of every file a footprint names.
    used: BTreeSet<String>,
    /// The board's own embedded files that no footprint uses: "'name' (type)".
    unused: BTreeSet<String>,
    /// Parts whose model names an embedded file the footprint does not hold.
    embedded: BTreeSet<String>,
    /// Parts whose footprint names more than one model; the first is read.
    extra: BTreeSet<String>,
    /// Parts whose model KiCad hides: not read.
    hidden: BTreeSet<String>,
    /// Parts whose model KiCad draws see-through: read, drawn solid.
    opacity: BTreeSet<String>,
}

fn flag(model: &Expr, key: &str) -> bool {
    model
        .list()
        .iter()
        .skip(2)
        .any(|entry| entry.atom() == key || (entry.head() == key && entry.arg(1) != "no"))
}

/// One `(file (name …) (type …) (data |…|) (checksum …))` entry: its name,
/// type and checksum, and its data when the entry holds it. `owner` names
/// where it stands in messages.
fn read_file(file: &Expr, owner: &str) -> Result<(EmbeddedRef, Option<String>), String> {
    if file.head() != "file" {
        return Err(format!("{owner}: unsupported '{}' in the embedded files", file.head()));
    }
    let (mut name, mut kind, mut data, mut checksum) = (None, None, None, None);
    for entry in file.list().iter().skip(1) {
        let slot = match entry.head() {
            "name" => &mut name,
            "type" => &mut kind,
            "checksum" => &mut checksum,
            "data" => {
                // KiCad writes the data between bars over many lines,
                // which reads as one atom a line.
                let joined: String = entry.list().iter().skip(1).map(Expr::atom).collect();
                data = Some(joined.trim_start_matches('|').trim_end_matches('|').to_owned());
                continue;
            }
            other => {
                return Err(format!("{owner}: unsupported '{other}' in embedded file '{}'", file.child("name").map_or("", |n| n.arg(1))));
            }
        };
        *slot = Some(entry.arg(1).to_owned());
    }
    let name = name.unwrap_or_default();
    let (Some(kind), Some(checksum)) = (kind, checksum) else {
        return Err(format!("{owner}: embedded file '{name}' lacks its type or checksum"));
    };
    let file = EmbeddedRef { name, kind, checksum };
    if let Some(problem) = file.problem() {
        return Err(format!("{owner}: {problem}"));
    }
    if let Some(data) = &data {
        let stored = crate::board::EmbeddedFile { checksum: file.checksum.clone(), data: data.clone() };
        if let Some(problem) = stored.problem() {
            return Err(format!("{owner}: {problem}"));
        }
    }
    Ok((file, data))
}

/// The files a placed footprint keeps inside the board file
/// (`(embedded_files (file (name …) (type …) (checksum …) [(data |…|)]) …)`):
/// named on the footprint, their data put in the board's store by checksum.
/// KiCad 10 keeps the data once in the board's own embedded files and only
/// the name, type and checksum on each footprint; such an entry's data is
/// looked up there ([`board_store`]).
pub(super) fn embedded(node: &Expr, reference: &str, warnings: &mut ModelWarnings) -> Result<Vec<EmbeddedRef>, String> {
    let mut files = Vec::new();
    for block in node.list().iter().filter(|field| field.head() == "embedded_files") {
        for file in block.list().iter().skip(1) {
            let (file, data) = read_file(file, reference)?;
            if files.iter().any(|other: &EmbeddedRef| other.name == file.name) {
                return Err(format!("{reference}: embedded file '{}' is named twice", file.name));
            }
            match data {
                Some(data) => {
                    warnings.store.entry(file.checksum.clone()).or_insert(data);
                }
                None => {
                    warnings.wanted.entry(file.checksum.clone()).or_default().insert(format!("{reference} '{}'", file.name));
                }
            }
            warnings.used.insert(file.checksum.clone());
            files.push(file);
        }
    }
    Ok(files)
}

/// The board's own embedded files (a top-level `(embedded_files …)`, where
/// KiCad 10 keeps each file's data once), read into the store after every
/// footprint: a footprint entry without data finds it here by checksum. A
/// file the board holds that no footprint uses is named in a warning and not
/// carried; a footprint entry whose data is in neither place is refused.
pub(super) fn board_store(root: &Expr, warnings: &mut ModelWarnings) -> Result<(), String> {
    for block in root.list().iter().filter(|field| field.head() == "embedded_files") {
        for file in block.list().iter().skip(1) {
            let (file, data) = read_file(file, "the board")?;
            let Some(data) = data else {
                return Err(format!("the board: embedded file '{}' lacks its data", file.name));
            };
            if warnings.used.contains(&file.checksum) {
                warnings.store.entry(file.checksum).or_insert(data);
            } else {
                warnings.unused.insert(format!("'{}' ({})", file.name, file.kind));
            }
        }
    }
    let mut missing: Vec<_> = warnings
        .wanted
        .iter()
        .filter(|(checksum, _)| !warnings.store.contains_key(*checksum))
        .flat_map(|(_, files)| files.iter().map(String::as_str))
        .collect();
    missing.sort_by(|a, b| crate::footprint::natural_cmp(a, b));
    if !missing.is_empty() {
        return Err(format!(
            "embedded files whose data is in neither the footprint nor the board's own embedded files: {}",
            missing.join(", ")
        ));
    }
    Ok(())
}

/// The data of a file KiCad keeps inside the board file: base64 of zstd.
pub fn decode(data: &str) -> Result<Vec<u8>, String> {
    let compressed = base64(data).ok_or("the embedded data is not base64")?;
    let mut decoder = ruzstd::decoding::StreamingDecoder::new(compressed.as_slice())
        .map_err(|error| format!("the embedded data is not zstd: {error}"))?;
    let mut out = Vec::new();
    std::io::Read::read_to_end(&mut decoder, &mut out).map_err(|error| format!("the embedded data does not decompress: {error}"))?;
    Ok(out)
}

/// Whether an embedded file can go back to KiCad as BREP holds it. KiCad 9
/// and 10 drop a model whose checksum does not match its data, and KiCad 10
/// then deletes the file when it saves. BREP never writes a checksum of its
/// own: the one read with the data goes back unchanged, after these checks.
/// The zstd frame must state its content size, which KiCad needs; without it,
/// KiCad reads the file as empty. Where the uncompressed file fills its last
/// 16-byte block, the checksum is recomputed and must match. KiCad's rule
/// for a shorter last block is not known, so such a file is carried exactly
/// as read: no BREP operation creates, changes or replaces embedded data.
pub fn check_for_kicad(file: &crate::board::EmbeddedFile) -> Result<(), String> {
    let compressed = base64(&file.data).ok_or("is not base64")?;
    let sized = match compressed.get(..5) {
        Some([0x28, 0xb5, 0x2f, 0xfd, descriptor]) => descriptor & 0xe0 != 0,
        _ => return Err("is not zstd".into()),
    };
    if !sized {
        return Err("is a zstd frame that does not state its size, which KiCad reads as empty".into());
    }
    let plain = decode(&file.data)?;
    match kicad_checksum(&plain) {
        Some(checksum) if !checksum.eq_ignore_ascii_case(&file.checksum) => {
            Err(format!("does not match its checksum {} (its data gives {checksum})", file.checksum))
        }
        _ => Ok(()),
    }
}

/// KiCad's checksum of an embedded file, where it is known: MurmurHash3
/// x64_128 of the uncompressed bytes with seed 0xABBA2345, h1 then h2 in
/// upper-case hex. Found by testing files that KiCad 9 and 10 wrote, and
/// confirmed only for files whose length is a multiple of 16; `None`
/// otherwise. MurmurHash3 is public domain; this follows its published
/// description.
pub fn kicad_checksum(plain: &[u8]) -> Option<String> {
    if plain.len() % 16 != 0 {
        return None;
    }
    const C1: u64 = 0x87c3_7b91_1142_53d5;
    const C2: u64 = 0x4cf5_ad43_2745_937f;
    let fmix = |mut k: u64| {
        k ^= k >> 33;
        k = k.wrapping_mul(0xff51_afd7_ed55_8ccd);
        k ^= k >> 33;
        k = k.wrapping_mul(0xc4ce_b9fe_1a85_ec53);
        k ^ (k >> 33)
    };
    let (mut h1, mut h2) = (0xABBA_2345_u64, 0xABBA_2345_u64);
    for block in plain.chunks_exact(16) {
        let k1 = u64::from_le_bytes(block[..8].try_into().unwrap());
        let k2 = u64::from_le_bytes(block[8..].try_into().unwrap());
        h1 ^= k1.wrapping_mul(C1).rotate_left(31).wrapping_mul(C2);
        h1 = h1.rotate_left(27).wrapping_add(h2).wrapping_mul(5).wrapping_add(0x52dc_e729);
        h2 ^= k2.wrapping_mul(C2).rotate_left(33).wrapping_mul(C1);
        h2 = h2.rotate_left(31).wrapping_add(h1).wrapping_mul(5).wrapping_add(0x3849_5ab5);
    }
    let length = plain.len() as u64;
    h1 ^= length;
    h2 ^= length;
    h1 = h1.wrapping_add(h2);
    h2 = h2.wrapping_add(h1);
    h1 = fmix(h1);
    h2 = fmix(h2);
    h1 = h1.wrapping_add(h2);
    h2 = h2.wrapping_add(h1);
    Some(format!("{h1:016X}{h2:016X}"))
}

fn base64(text: &str) -> Option<Vec<u8>> {
    let value = |b: u8| match b {
        b'A'..=b'Z' => Some(b - b'A'),
        b'a'..=b'z' => Some(b - b'a' + 26),
        b'0'..=b'9' => Some(b - b'0' + 52),
        b'+' => Some(62),
        b'/' => Some(63),
        _ => None,
    };
    let text = text.trim_end_matches('=').as_bytes();
    if text.len() % 4 == 1 {
        return None;
    }
    let mut out = Vec::with_capacity(text.len() * 3 / 4);
    for chunk in text.chunks(4) {
        let mut word = 0u32;
        for (n, &b) in chunk.iter().enumerate() {
            word |= u32::from(value(b)?) << (18 - 6 * n);
        }
        out.extend_from_slice(&word.to_be_bytes()[1..chunk.len()]);
    }
    Some(out)
}

/// The model a placed footprint names for its part: the first one KiCad shows.
/// A model inside the board file stays named by its `kicad-embed://` path for
/// the host to read from the footprint's `embedded` files.
pub(super) fn read(
    node: &Expr,
    reference: &str,
    embedded: &[EmbeddedRef],
    warnings: &mut ModelWarnings,
) -> Result<Option<Model>, String> {
    let models: Vec<&Expr> = node
        .list()
        .iter()
        .filter(|field| field.head() == "model" && !field.arg(1).trim().is_empty())
        .collect();
    if models.len() > 1 {
        warnings.extra.insert(reference.to_owned());
    }
    let Some(model) = models.first() else {
        return Ok(None);
    };
    if flag(model, "hide") {
        warnings.hidden.insert(reference.to_owned());
        return Ok(None);
    }
    if model.child("opacity").is_some_and(|o| o.number(1).is_ok_and(|v| v < 1.)) {
        warnings.opacity.insert(reference.to_owned());
    }
    let model = crate::kicad::model_entry(model).map_err(|error| format!("{reference} 3D model: {error}"))?;
    if model.path.starts_with(EMBEDDED_PREFIX) && model.embedded_file(embedded).is_none() {
        warnings.embedded.insert(reference.to_owned());
        return Ok(None);
    }
    Ok(Some(model))
}

impl ModelWarnings {
    /// The board's embedded file data, once each, sorted by checksum.
    pub(super) fn take_store(&mut self) -> Vec<crate::board::EmbeddedFile> {
        std::mem::take(&mut self.store)
            .into_iter()
            .map(|(checksum, data)| crate::board::EmbeddedFile { checksum, data })
            .collect()
    }
    pub(super) fn into_warnings(self) -> Vec<String> {
        let list = |set: &BTreeSet<String>| {
            let mut names: Vec<_> = set.iter().map(String::as_str).collect();
            names.sort_by(|a, b| crate::footprint::natural_cmp(a, b));
            names.join(", ")
        };
        let mut warnings = Vec::new();
        for (set, what) in [
            (&self.embedded, "name a 3D model inside the board file (kicad-embed://) that the footprint does not hold; they import without a model"),
            (&self.extra, "name more than one 3D model; the first is read"),
            (&self.hidden, "hide their 3D model; it is not read"),
            (&self.opacity, "draw their 3D model see-through; it is drawn solid"),
        ] {
            if !set.is_empty() {
                warnings.push(format!("{} KiCad footprints {what}: {}", set.len(), list(set)));
            }
        }
        if !self.unused.is_empty() {
            warnings.push(format!(
                "Files embedded in the KiCad board that no footprint uses are not carried: {}",
                list(&self.unused)
            ));
        }
        warnings
    }
}
