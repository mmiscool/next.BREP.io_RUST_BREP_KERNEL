//! A document of one `Part::Feature` per solid.

use super::DOCUMENT;
use crate::opencascade_brep::export_opencascade_brep;
use crate::three_mf::write::{xml_escape, ZipWriter};
use crate::topology::BrepSolid;
use std::fmt::Write as _;

/// Write a FreeCAD document named `document_name` that holds each solid as an
/// object labelled with its name.
pub fn export_fcstd(document_name: &str, solids: &[(&str, &BrepSolid)]) -> Result<Vec<u8>, String> {
    let failed = |e: String| format!("fcstd_export: {e}");
    if solids.is_empty() {
        return Err(failed("there is no solid to write".into()));
    }
    let mut objects = String::new();
    let mut data = String::new();
    let mut shapes = Vec::new();
    for (k, (name, solid)) in solids.iter().enumerate() {
        // An object's key is a plain identifier; its label is free text.
        let key = format!("Solid{:03}", k + 1);
        let file = format!("{key}.Shape.brp");
        let text = export_opencascade_brep(&[solid]).map_err(|e| failed(format!("{name}: {e}")))?;
        let _ = writeln!(objects, "        <Object type=\"Part::Feature\" name=\"{key}\" id=\"{}\"/>", k + 1);
        let _ = write!(
            data,
            r#"        <Object name="{key}">
            <Properties Count="4" TransientCount="0">
                <Property name="Label" type="App::PropertyString">
                    <String value="{label}"/>
                </Property>
                <Property name="Placement" type="App::PropertyPlacement">
                    <PropertyPlacement Px="0" Py="0" Pz="0" Q0="0" Q1="0" Q2="0" Q3="1"/>
                </Property>
                <Property name="Shape" type="Part::PropertyPartShape">
                    <Part file="{file}"/>
                </Property>
                <Property name="Visibility" type="App::PropertyBool">
                    <Bool value="true"/>
                </Property>
            </Properties>
        </Object>
"#,
            label = xml_escape(name)
        );
        shapes.push((file, text));
    }
    let count = solids.len();
    let document = format!(
        r#"<?xml version='1.0' encoding='utf-8'?>
<Document SchemaVersion="4" FileVersion="1">
    <Properties Count="1" TransientCount="0">
        <Property name="Label" type="App::PropertyString">
            <String value="{}"/>
        </Property>
    </Properties>
    <Objects Count="{count}">
{objects}    </Objects>
    <ObjectData Count="{count}">
{data}    </ObjectData>
</Document>
"#,
        xml_escape(document_name)
    );
    let mut zip = ZipWriter::new("fcstd_export");
    // The document comes first: its readers take the files in its order.
    zip.add(DOCUMENT, document.as_bytes())?;
    for (file, text) in &shapes {
        zip.add(file, text.as_bytes())?;
    }
    zip.finish()
}
