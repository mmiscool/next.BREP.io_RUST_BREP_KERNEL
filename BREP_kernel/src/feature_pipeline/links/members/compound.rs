//! A compound cope joins two solved neighbour bodies to one directed blank.
use super::*;
use serde::Serialize;

pub(super) struct Cope {
    end: usize,
    sources: [usize; 2],
}

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct CompoundReview {
    pub preview_key: String,
    pub branch: String,
    pub end: &'static str,
    pub neighbours: [String; 2],
    pub blank_mm: f64,
    pub removed_mm3: f64,
}

pub(super) fn at_node(
    lines: &[Value],
    rule: &Value,
    ends: &[(usize, usize)],
    through: &[usize],
) -> Result<(usize, Cope), String> {
    let branch = text(rule, "line");
    let end_name = text(rule, "end");
    let &(index, end) = ends
        .iter()
        .find(|&&(i, e)| lines[i] == branch && ["START", "END"][e] == end_name)
        .ok_or_else(|| format!("{branch} {end_name}: choose a branch end at the node"))?;
    let tools = rule["tools"]
        .as_array()
        .filter(|tools| tools.len() == 2 && tools[0] != tools[1])
        .ok_or_else(|| format!("{branch} {end_name}: choose two different cope neighbours"))?;
    let source = |value: &Value| {
        let name = value.as_str().unwrap_or("");
        lines
            .iter()
            .position(|line| line == name)
            .filter(|&i| i != index && (through.contains(&i) || ends.iter().any(|&(j, _)| j == i)))
            .ok_or_else(|| {
                format!("{branch} {end_name}: cope neighbour '{name}' does not meet this end")
            })
    };
    let sources = [source(&tools[0])?, source(&tools[1])?];
    if ends.len() + through.len() != 3 {
        return Err(format!(
            "{branch} {end_name}: a compound cope requires exactly two neighbours at the node"
        ));
    }
    Ok((index, Cope { end, sources }))
}

pub(super) fn attach(
    doc: &mut Value,
    context: &str,
    ids: &[String],
    lines: &[Value],
    branch: usize,
    cope: &Cope,
    layout_key: u64,
) -> Result<CompoundReview, String> {
    let target = &ids[branch + 1];
    let branch_line = lines[branch].as_str().ok_or("Missing cope branch")?;
    let end = ["START", "END"][cope.end];
    let neighbours = cope
        .sources
        .map(|index| lines[index].as_str().unwrap_or_default().to_owned());
    let mut links = Vec::with_capacity(2);
    for (&index, name) in cope.sources.iter().zip(&neighbours) {
        let occurrence = &ids[index + 1];
        let id = append(
            doc,
            context,
            &format!("{occurrence}:FRAME4"),
            target,
            ASSEMBLY,
            true,
            None,
        )
        .map_err(|reason| {
            format!("{branch_line} {end}: cope neighbour '{name}' ({occurrence}): {reason}")
        })?;
        links.push(id);
    }
    let placement = features(doc)
        .iter()
        .find(|feature| extract_id(&feature["inputParams"]) == *target)
        .ok_or("Missing cope branch occurrence")?;
    let part = text(&placement["inputParams"], "partName").to_owned();
    let mut entry: PartsLibraryEntry = serde_json::from_value(doc["partsLibrary"][&part].clone())
        .map_err(|error| error.to_string())?;
    let history = entry.document["features"]
        .as_array_mut()
        .ok_or("Missing cope branch history")?;
    let frame_index = history
        .iter()
        .position(|feature| feature["type"] == "FRAME")
        .ok_or("Missing cope blank")?;
    let mut frame = history.remove(frame_index);
    let refs = frame["inputParams"]["path"]
        .as_array_mut()
        .ok_or("Missing cope blank references")?;
    refs.extend(links.iter().map(|id| json!(format!("{id}:Body"))));
    frame["inputParams"]["cope"] = json!(end);
    frame["inputParams"]["compoundSources"] = json!(neighbours);
    for (link, (&index, name)) in links.iter().zip(cope.sources.iter().zip(&neighbours)) {
        let feature = history
            .iter_mut()
            .find(|feature| extract_id(&feature["inputParams"]) == *link)
            .ok_or("Missing cope cutter link")?;
        feature["inputParams"]["source"]["frameCope"] = json!({
            "layout": ids[0], "index": index, "line": name
        });
    }
    let cutters: Vec<_> = history
        .iter()
        .map(|feature| &feature["persistentData"]["linkCache"]["snapshot"])
        .cloned()
        .collect();
    history.push(frame);
    let built = library::rebuild_part(&entry.document)
        .map_err(|reason| format!("{branch_line} {end}: {reason}"))?;
    let blank = built
        .member_cuts
        .iter()
        .find(|cut| cut.id == "FRAME4")
        .ok_or("Missing solved cope blank")?;
    let snapshot = crate::restore_solids(&built.snapshot)?;
    let solid = snapshot
        .solids
        .iter()
        .find(|body| body.name == "FRAME4")
        .ok_or("Missing finished cope solid")?;
    let finished = brep_topology::solid_mass_properties(&solid.solid)?
        .volume
        .abs();
    let preview_key = format!(
        "{:016x}",
        library::stable_json_hash(&json!([part, layout_key, cutters, blank, built.snapshot]))
    );
    let review = CompoundReview {
        preview_key,
        branch: branch_line.into(),
        end,
        neighbours,
        blank_mm: blank.length,
        removed_mm3: blank.volume - finished,
    };
    rebuild(&mut entry)?;
    entry.source_signature = format!("{:016x}", entry.doc_hash);
    entry.save_rows();
    doc["partsLibrary"][part] = serde_json::to_value(entry).map_err(|error| error.to_string())?;
    Ok(review)
}
