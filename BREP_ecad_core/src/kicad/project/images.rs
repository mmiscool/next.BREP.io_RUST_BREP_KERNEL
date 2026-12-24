use super::{Expr, xy};
use crate::Uuid;
use crate::note::{ImageData, ImageNote, Note};
use std::collections::BTreeSet;

pub(super) fn read(item: &Expr) -> Result<Note, String> {
    let mut fields = BTreeSet::new();
    for field in item.list().iter().skip(1) {
        let name = field.head();
        if !fields.insert(name) {
            return Err(format!("Duplicate '{name}' on a KiCad schematic image"));
        }
        let len = field.list().len();
        let valid = match name {
            "at" => len == 3,
            "scale" | "uuid" => len == 2,
            "data" => len > 1 && field.list()[1..].iter().all(|part| !part.atom().is_empty()),
            _ => return Err(format!("Unsupported '{name}' on a KiCad schematic image")),
        };
        if !valid {
            return Err(format!("Invalid '{name}' on a KiCad schematic image"));
        }
    }
    let at = xy(item.required("at")?)?;
    let scale = item.child("scale").map_or("1", |field| field.arg(1));
    let data = item.required("data")?.list()[1..]
        .iter()
        .map(Expr::atom)
        .collect::<String>();
    let image = ImageNote {
        id: Uuid::new_v4(),
        at,
        scale: scale.to_owned(),
        data: ImageData::try_from(data)?,
    };
    image.check()?;
    Ok(Note::Image(image))
}
