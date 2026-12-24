//! `surface()` height maps, read as OpenSCAD reads them: a text grid of
//! numbers, or a PNG image whose pixels' brightness gives the heights. The
//! file's content decides which (a PNG by its signature), not its name.
//!
//! The grid's points stand one unit apart, column `x` along X and row `y`
//! along Y. A text grid's first row lies at `y = 0`; an image's top row lies
//! furthest along Y. The solid stands on a floor below the lowest height:
//! one unit below it for an image, and for a text grid one unit below it or
//! at zero, whichever is lower.

use crate::three_mf::{crc32, inflate::inflate};

/// The most grid points read: the solid has four faces per cell, and a
/// grid of 100 by 100 takes some 12 s to build and check.
pub const MAX_SURFACE_POINTS: usize = 10_000;

/// A height map, read.
#[derive(Clone, Debug, PartialEq)]
pub struct Heights {
    /// `rows[y][x]`, every row `columns` long (a text grid's short rows end
    /// in zeros, as OpenSCAD fills them).
    pub rows: Vec<Vec<f64>>,
    pub columns: usize,
    /// The height the solid stands on.
    pub floor: f64,
}

/// Why a height map gives no solid.
#[derive(Clone, Debug, PartialEq)]
pub enum SurfaceUnread {
    /// OpenSCAD itself reads nothing from the file: a warning, and no solid.
    Nothing(String),
    /// The importer cannot build what OpenSCAD would: refused by name.
    Unbuilt(String),
}

/// Reads a height map file; `invert` turns an image's heights upside down (a
/// text grid ignores it).
pub fn read_surface(data: &[u8], invert: bool) -> Result<Heights, SurfaceUnread> {
    let heights = if data.starts_with(&PNG_SIGNATURE) { read_png(data, invert)? } else { read_grid(data)? };
    if heights.rows.len() < 2 || heights.columns < 2 {
        return Err(SurfaceUnread::Nothing("one row or one column of heights encloses no volume".into()));
    }
    // A short row's zeros may lie on the floor: at the rim the wall tapers
    // to them, but inside the grid the top would touch the floor.
    let (w, d) = (heights.columns, heights.rows.len());
    let inside = |x: usize, y: usize| x > 0 && y > 0 && x + 1 < w && y + 1 < d;
    if heights.rows.iter().enumerate().any(|(y, row)| row.iter().enumerate().any(|(x, &h)| inside(x, y) && h <= heights.floor)) {
        return Err(SurfaceUnread::Unbuilt("a missing height inside the grid lies on the floor, where the top would touch it".into()));
    }
    Ok(heights)
}

/// A text grid: rows of numbers split by spaces or tabs; blank lines and
/// lines whose first character past the blanks is `#` are skipped. Anything
/// else in the file, OpenSCAD reads none of it.
fn read_grid(data: &[u8]) -> Result<Heights, SurfaceUnread> {
    let text = std::str::from_utf8(data).map_err(|_| SurfaceUnread::Nothing("the file is not text or a PNG image".into()))?;
    let mut rows: Vec<Vec<f64>> = Vec::new();
    let mut points = 0usize;
    for (n, line) in text.split('\n').enumerate() {
        let line = line.strip_suffix('\r').unwrap_or(line);
        let words: Vec<&str> = line.split([' ', '\t']).filter(|w| !w.is_empty()).collect();
        if words.is_empty() || words[0].starts_with('#') {
            continue;
        }
        let row = words
            .iter()
            .map(|w| grid_number(w).ok_or_else(|| SurfaceUnread::Nothing(format!("line {}: \"{w}\" is not a number", n + 1))))
            .collect::<Result<Vec<f64>, _>>()?;
        points += row.len();
        if points > MAX_SURFACE_POINTS {
            return Err(SurfaceUnread::Unbuilt(format!("more than {MAX_SURFACE_POINTS} heights")));
        }
        rows.push(row);
    }
    if rows.is_empty() {
        return Err(SurfaceUnread::Nothing("the file holds no heights".into()));
    }
    let columns = rows.iter().map(Vec::len).max().unwrap_or(0);
    let lowest = rows.iter().flatten().copied().fold(f64::INFINITY, f64::min);
    if rows.len().saturating_mul(columns) > MAX_SURFACE_POINTS {
        return Err(SurfaceUnread::Unbuilt(format!("more than {MAX_SURFACE_POINTS} heights")));
    }
    for row in &mut rows {
        row.resize(columns, 0.0);
    }
    Ok(Heights { rows, columns, floor: (lowest - 1.0).min(0.0) })
}

/// A decimal number as a text grid writes it: a sign, digits with a point
/// anywhere among them, an exponent; finite once read.
fn grid_number(word: &str) -> Option<f64> {
    let body = word.strip_prefix(['+', '-']).unwrap_or(word);
    let (mantissa, exponent) = match body.find(['e', 'E']) {
        Some(i) => (&body[..i], Some(&body[i + 1..])),
        None => (body, None),
    };
    let digits = mantissa.bytes().filter(u8::is_ascii_digit).count();
    let points = mantissa.bytes().filter(|&b| b == b'.').count();
    let mantissa_ok = digits > 0 && points <= 1 && digits + points == mantissa.len();
    let exponent_ok = exponent.is_none_or(|e| {
        let e = e.strip_prefix(['+', '-']).unwrap_or(e);
        !e.is_empty() && e.bytes().all(|b| b.is_ascii_digit())
    });
    if !(mantissa_ok && exponent_ok) {
        return None;
    }
    word.parse::<f64>().ok().filter(|v| v.is_finite())
}

const PNG_SIGNATURE: [u8; 8] = [0x89, b'P', b'N', b'G', b'\r', b'\n', 0x1a, b'\n'];

/// A PNG image: each pixel's height is 100 times its brightness (0 to 1;
/// red, green and blue weighted 0.2126, 0.7152 and 0.0722; transparency
/// not counted), its negative with `invert`.
fn read_png(data: &[u8], invert: bool) -> Result<Heights, SurfaceUnread> {
    let bad = |why: &str| SurfaceUnread::Unbuilt(format!("the PNG image {why}"));
    let mut at = PNG_SIGNATURE.len();
    let mut header: Option<[u8; 13]> = None;
    let (mut palette, mut compressed) = (Vec::new(), Vec::new());
    loop {
        let Some(head) = data.get(at..at + 8) else { return Err(bad("ends before its last chunk")) };
        let length = u32::from_be_bytes([head[0], head[1], head[2], head[3]]) as usize;
        let kind = [head[4], head[5], head[6], head[7]];
        let Some(body) = data.get(at + 8..at + 8 + length) else { return Err(bad("ends inside a chunk")) };
        let Some(crc) = data.get(at + 8 + length..at + 12 + length) else { return Err(bad("ends inside a chunk")) };
        if crc32(&data[at + 4..at + 8 + length]) != u32::from_be_bytes([crc[0], crc[1], crc[2], crc[3]]) {
            return Err(bad(&format!("is damaged: chunk {} fails its check", String::from_utf8_lossy(&kind))));
        }
        at += 12 + length;
        match &kind {
            b"IHDR" => header = Some(body.try_into().map_err(|_| bad("has a header of the wrong size"))?),
            b"PLTE" => palette = body.to_vec(),
            b"IDAT" => compressed.extend_from_slice(body),
            b"IEND" => break,
            // A chunk the decoder must understand that it does not.
            _ if kind[0] & 0x20 == 0 => return Err(bad(&format!("holds a chunk {} not read", String::from_utf8_lossy(&kind)))),
            _ => {}
        }
    }
    let Some(h) = header else { return Err(bad("has no header")) };
    let width = u32::from_be_bytes([h[0], h[1], h[2], h[3]]) as usize;
    let height = u32::from_be_bytes([h[4], h[5], h[6], h[7]]) as usize;
    let (depth, colour, interlaced) = (h[8], h[9], h[12]);
    if h[10] != 0 || h[11] != 0 || interlaced > 1 {
        return Err(bad("uses a compression, filter or interlace method PNG does not define"));
    }
    let channels = match (colour, depth) {
        (0, 1 | 2 | 4 | 8 | 16) => 1,
        (3, 1 | 2 | 4 | 8) => 1,
        (2 | 6 | 4, 8 | 16) => [0, 0, 3, 0, 2, 0, 4][colour as usize],
        _ => return Err(bad(&format!("has colour type {colour} at {depth} bits, which PNG does not define"))),
    };
    if width == 0 || height == 0 {
        return Err(bad("has no pixels"));
    }
    if width.saturating_mul(height) > MAX_SURFACE_POINTS {
        return Err(SurfaceUnread::Unbuilt(format!("more than {MAX_SURFACE_POINTS} heights")));
    }
    if compressed.len() < 2 || compressed[0] & 0x0f != 8 || (u16::from(compressed[0]) << 8 | u16::from(compressed[1])) % 31 != 0 {
        return Err(bad("has image data that is not a zlib stream"));
    }
    let bits = channels * depth as usize;
    let line = |w: usize| 1 + (w * bits).div_ceil(8);
    // The passes: each pass's first pixel and step across and down.
    let passes: &[(usize, usize, usize, usize)] = if interlaced == 1 {
        &[(0, 0, 8, 8), (4, 0, 8, 8), (0, 4, 4, 8), (2, 0, 4, 4), (0, 2, 2, 4), (1, 0, 2, 2), (0, 1, 1, 2)]
    } else {
        &[(0, 0, 1, 1)]
    };
    let size = |&(x0, y0, dx, dy): &(usize, usize, usize, usize)| ((width + dx - 1 - x0) / dx, (height + dy - 1 - y0) / dy);
    let expected: usize = passes.iter().map(size).filter(|&(w, h)| w > 0 && h > 0).map(|(w, h)| h * line(w)).sum();
    let raw = inflate(&compressed[2..], expected).map_err(|e| bad(&format!("has image data that does not decompress: {e}")))?;
    if raw.len() != expected {
        return Err(bad("has image data of the wrong size"));
    }
    let max = ((1u32 << depth) - 1) as f64;
    let mut brightness = vec![vec![0.0; width]; height];
    let mut at = 0;
    for pass in passes {
        let (w, h) = size(pass);
        if w == 0 || h == 0 {
            continue;
        }
        let stride = line(w) - 1;
        let step = bits.div_ceil(8);
        let mut previous = vec![0u8; stride];
        for row in 0..h {
            let filter = raw[at];
            let mut current = raw[at + 1..at + 1 + stride].to_vec();
            at += 1 + stride;
            for i in 0..stride {
                let a = if i >= step { current[i - step] } else { 0 };
                let (b, c) = (previous[i], if i >= step { previous[i - step] } else { 0 });
                current[i] = current[i].wrapping_add(match filter {
                    0 => 0,
                    1 => a,
                    2 => b,
                    3 => ((u16::from(a) + u16::from(b)) / 2) as u8,
                    4 => paeth(a, b, c),
                    _ => return Err(bad(&format!("uses line filter {filter}, which PNG does not define"))),
                });
            }
            let sample = |k: usize| -> u32 {
                match depth {
                    16 => u32::from(current[2 * k]) << 8 | u32::from(current[2 * k + 1]),
                    8 => u32::from(current[k]),
                    d => u32::from(current[k * d as usize / 8] >> (8 - d as usize - k * d as usize % 8)) & ((1 << d) - 1),
                }
            };
            for x in 0..w {
                let k = x * channels;
                let value = match colour {
                    0 | 4 => sample(k) as f64 / max,
                    2 | 6 => (0.2126 * sample(k) as f64 + 0.7152 * sample(k + 1) as f64 + 0.0722 * sample(k + 2) as f64) / max,
                    _ => {
                        let i = sample(k) as usize;
                        let Some(rgb) = palette.get(3 * i..3 * i + 3) else { return Err(bad("names a colour past its palette")) };
                        (0.2126 * f64::from(rgb[0]) + 0.7152 * f64::from(rgb[1]) + 0.0722 * f64::from(rgb[2])) / 255.0
                    }
                };
                let (x0, y0, dx, dy) = *pass;
                brightness[y0 + row * dy][x0 + x * dx] = value;
            }
            previous = current;
        }
    }
    let sign = if invert { -100.0 } else { 100.0 };
    let rows: Vec<Vec<f64>> = brightness.into_iter().rev().map(|row| row.into_iter().map(|v| sign * v).collect()).collect();
    let lowest = rows.iter().flatten().copied().fold(f64::INFINITY, f64::min);
    Ok(Heights { rows, columns: width, floor: lowest - 1.0 })
}

fn paeth(a: u8, b: u8, c: u8) -> u8 {
    let p = i16::from(a) + i16::from(b) - i16::from(c);
    let (pa, pb, pc) = ((p - i16::from(a)).abs(), (p - i16::from(b)).abs(), (p - i16::from(c)).abs());
    if pa <= pb && pa <= pc {
        a
    } else if pb <= pc {
        b
    } else {
        c
    }
}
