use super::{Ids, xy};
use crate::note::ImageNote;
use std::fmt::Write;

pub(super) fn write(out: &mut String, image: &ImageNote, ids: &mut Ids) {
    writeln!(
        out,
        "  (image (at {}) (scale {}) (uuid \"{}\") (data",
        xy(image.at),
        image.scale,
        ids.next()
    )
    .unwrap();
    for chunk in image.data.encoded().as_bytes().chunks(76) {
        let atom = std::str::from_utf8(chunk).expect("validated base64 is ASCII");
        writeln!(out, "    \"{atom}\"").unwrap();
    }
    out.push_str("  ))\n");
}
