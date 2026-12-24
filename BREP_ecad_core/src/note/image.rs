//! Embedded raster data in schematic notes.

use crate::Point;
use base64::{Engine, engine::general_purpose::STANDARD};
use image::{DynamicImage, ImageDecoder, ImageFormat, ImageReader, Limits, RgbaImage};
use serde::{Deserialize, Serialize};
use std::{io::Cursor, sync::Arc};
use uuid::Uuid;

pub const IMAGES_DOCUMENT_VERSION: u32 = 18;

const MAX_BYTES: usize = 16 * 1024 * 1024;
const MAX_SIDE: u32 = 8192;
const MAX_PIXELS: u64 = 16 * 1024 * 1024;

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(try_from = "String", into = "String")]
pub struct ImageData(Arc<CheckedImage>);

#[derive(Debug, PartialEq, Eq)]
struct CheckedImage {
    /// Concatenated KiCad data atoms. Splitting this string for output does
    /// not encode the raster again or change its underlying bytes.
    encoded: String,
    dimensions: [u32; 2],
    /// Pixels per inch, as KiCad sizes the image on the sheet.
    ppi: u32,
}

impl TryFrom<String> for ImageData {
    type Error = String;

    fn try_from(encoded: String) -> Result<Self, Self::Error> {
        let (raster, ppi) = decode(&encoded)?;
        Ok(Self(Arc::new(CheckedImage {
            encoded,
            dimensions: [raster.width(), raster.height()],
            ppi,
        })))
    }
}

impl From<ImageData> for String {
    fn from(data: ImageData) -> Self {
        data.0.encoded.clone()
    }
}

impl ImageData {
    pub fn encoded(&self) -> &str {
        &self.0.encoded
    }

    pub fn dimensions(&self) -> [u32; 2] {
        self.0.dimensions
    }

    /// Pixels per inch from the file's own resolution, read as KiCad 9 and 10
    /// read it; 300 when the file states none.
    pub fn ppi(&self) -> u32 {
        self.0.ppi
    }

    pub fn raster(&self, max_side: u32) -> Result<RgbaImage, String> {
        let (raster, _) = decode(self.encoded())?;
        let raster = if raster.width().max(raster.height()) > max_side {
            raster.resize(max_side, max_side, image::imageops::FilterType::Triangle)
        } else {
            raster
        };
        Ok(raster.into_rgba8())
    }
}

fn decode(encoded: &str) -> Result<(DynamicImage, u32), String> {
    if encoded.len() > MAX_BYTES.div_ceil(3) * 4 {
        return Err("Schematic image data exceeds 16 MiB".into());
    }
    let mut bytes = STANDARD
        .decode(encoded)
        .map_err(|error| format!("Schematic image has invalid base64 data: {error}"))?;
    if bytes.len() > MAX_BYTES {
        return Err("Schematic image data exceeds 16 MiB".into());
    }
    let format = image::guess_format(&bytes)
        .map_err(|_| "Schematic image data is not a PNG or BMP".to_owned())?;
    if !matches!(format, ImageFormat::Png | ImageFormat::Bmp) {
        return Err(format!(
            "Unsupported schematic image format {format:?}; expected PNG or BMP"
        ));
    }
    let ppi = match format {
        ImageFormat::Png => png_ppi(&bytes),
        _ => bmp_ppi(&bytes),
    }
    .filter(|ppi| *ppi > 0)
    .unwrap_or(DEFAULT_PPI);
    if format == ImageFormat::Bmp {
        expose_bmp_alpha(&mut bytes);
    }
    let mut reader = ImageReader::with_format(Cursor::new(bytes), format);
    let mut limits = Limits::default();
    limits.max_image_width = Some(MAX_SIDE);
    limits.max_image_height = Some(MAX_SIDE);
    limits.max_alloc = Some(128 * 1024 * 1024);
    reader.limits(limits);
    let invalid = |error| format!("Cannot decode schematic image: {error}");
    let decoder = reader.into_decoder().map_err(invalid)?;
    let (width, height) = decoder.dimensions();
    if width == 0 || height == 0 || u64::from(width) * u64::from(height) > MAX_PIXELS {
        return Err("Schematic image needs from 1 to 16777216 pixels".into());
    }
    Ok((DynamicImage::from_decoder(decoder).map_err(invalid)?, ppi))
}

/// KiCad's resolution for an image that states none.
const DEFAULT_PPI: u32 = 300;

/// Pixels per inch from pixels per metre, as KiCad 9 and 10 size images:
/// whole pixels per centimetre, then rounded to whole pixels per inch
/// (3779 gives 94, 5906 gives 150, 11811 gives 300).
fn ppi_from_per_metre(per_metre: u32) -> u32 {
    (f64::from(per_metre / 100) * 2.54).round() as u32
}

/// The x resolution of a PNG's pHYs chunk. With the unit unknown (0), KiCad
/// takes the number as pixels per inch.
fn png_ppi(bytes: &[u8]) -> Option<u32> {
    let mut at = 8;
    while let Some(head) = bytes.get(at..at + 8) {
        let length = u32::from_be_bytes(head[..4].try_into().unwrap()) as usize;
        let kind = &head[4..8];
        if kind == b"IDAT" || kind == b"IEND" {
            return None;
        }
        if kind == b"pHYs" {
            let body = bytes.get(at + 8..at + 8 + length).filter(|_| length == 9)?;
            let per_unit = u32::from_be_bytes(body[..4].try_into().unwrap());
            return Some(if body[8] == 1 { ppi_from_per_metre(per_unit) } else { per_unit });
        }
        at = at.checked_add(12)?.checked_add(length)?;
    }
    None
}

/// The x resolution of a BMP with a 40-byte or larger information header.
fn bmp_ppi(bytes: &[u8]) -> Option<u32> {
    let header = u32::from_le_bytes(bytes.get(14..18)?.try_into().unwrap());
    if header < 40 {
        return None;
    }
    let per_metre = i32::from_le_bytes(bytes.get(38..42)?.try_into().unwrap());
    u32::try_from(per_metre).ok().map(ppi_from_per_metre)
}

/// Tell the BMP decoder about opacity in legacy 32-bit BI_RGB data. A zero
/// fourth byte throughout is the usual padding for opaque BMPs. With a mix of
/// opacity values, supply channel masks in the temporary decoder input. The
/// saved payload still has its original header, pixels and any trailing data.
fn expose_bmp_alpha(bytes: &mut Vec<u8>) {
    let Some(header) = bytes.get(..54) else {
        return;
    };
    if header[14..18] != 40_u32.to_le_bytes()
        || header[28..30] != 32_u16.to_le_bytes()
        || header[30..34] != 0_u32.to_le_bytes()
    {
        return;
    }
    let width = i32::from_le_bytes(header[18..22].try_into().unwrap());
    let height = i32::from_le_bytes(header[22..26].try_into().unwrap());
    let offset = u32::from_le_bytes(header[10..14].try_into().unwrap()) as usize;
    let pixel_count = u64::from(width.unsigned_abs()) * u64::from(height.unsigned_abs());
    if width <= 0 || height == 0 || offset < 54 || pixel_count > MAX_PIXELS {
        return;
    }
    let Some(end) = offset.checked_add(pixel_count as usize * 4) else {
        return;
    };
    let Some(pixels) = bytes.get(offset..end) else {
        return;
    };
    if !pixels.chunks_exact(4).any(|pixel| pixel[3] != 0)
        || !pixels.chunks_exact(4).any(|pixel| pixel[3] != 255)
    {
        return;
    }
    // BITMAPV3INFOHEADER extends the 40-byte header with four 32-bit masks.
    let masks = [0x00ff_0000_u32, 0x0000_ff00, 0x0000_00ff, 0xff00_0000];
    bytes.splice(54..54, masks.into_iter().flat_map(u32::to_le_bytes));
    let offset = (offset + 16) as u32;
    bytes[10..14].copy_from_slice(&offset.to_le_bytes());
    bytes[14..18].copy_from_slice(&56_u32.to_le_bytes());
    bytes[30..34].copy_from_slice(&3_u32.to_le_bytes());
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct ImageNote {
    pub id: Uuid,
    /// Centre of the image in micrometres relative to its schematic page.
    pub at: Point,
    /// The original KiCad scale token, kept without rounding on export.
    pub scale: String,
    pub data: ImageData,
}

impl ImageNote {
    pub fn scale_factor(&self) -> Option<f64> {
        self.scale
            .parse::<f64>()
            .ok()
            .filter(|value| value.is_finite() && *value > 0.)
    }

    pub fn size_um(&self) -> Option<[f64; 2]> {
        let micrometres_per_pixel = self.scale_factor()? * 25_400. / f64::from(self.data.ppi());
        let size = self
            .data
            .dimensions()
            .map(|pixels| f64::from(pixels) * micrometres_per_pixel);
        size.into_iter()
            .all(|side| side > 0. && side <= 200_000_000.)
            .then_some(size)
    }

    pub(crate) fn check(&self) -> Result<(), String> {
        if self.scale_factor().is_none() {
            return Err("A schematic image needs a positive, finite scale".into());
        }
        if self.size_um().is_none() {
            return Err("Schematic image size exceeds the sheet drawing area".into());
        }
        Ok(())
    }
}
