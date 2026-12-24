//! A live projection of weld features and their latest solved geometry.
use super::EngineState;
use brep_kernel::feature_pipeline::weldment::View;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet, HashMap};

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WeldJointRow {
    pub id: String,
    pub kind: String,
    pub status: String,
    pub references: Vec<WeldJointReference>,
    pub participants: Vec<WeldJointParticipant>,
    pub solved_faces: Vec<String>,
    pub bodies: Vec<String>,
    pub callouts: Vec<WeldJointCallout>,
}

#[derive(Debug, Serialize)]
pub struct WeldJointReference {
    pub name: String,
    pub kind: Option<&'static str>,
}

#[derive(Debug, Clone, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WeldJointParticipant {
    pub solid: String,
    pub occurrence_path: Option<String>,
    pub present: bool,
}

fn bead_volume(handles: &HashMap<String, u32>, bead: &str) -> Option<f64> {
    handles.get(bead).and_then(|&handle| brep_kernel::mass_measures_handle_native(handle).ok())
        .map(|properties| properties.volume.abs())
        .filter(|volume| volume.is_finite() && *volume > 0.0)
}

#[derive(Debug, Serialize)]
#[serde(rename_all = "camelCase")]
pub struct WeldJointCallout {
    pub view: String,
    pub annotation: String,
    pub enabled: bool,
}

pub(super) fn weld_owns_body(id: &str, name: &str) -> bool {
    name == id
        || name
            .strip_prefix(id)
            .is_some_and(|suffix| suffix.starts_with(":Bead"))
}

fn weld_callout_target(annotation: &brep_kernel::PmiAnnotation) -> Option<&str> {
    annotation.params["weld"]
        .as_str()
        .map(str::trim)
        .filter(|id| !id.is_empty())
}

pub(super) fn weld_occurrence_path(owner: &crate::pipeline::ComponentSnapshot, solid: &str) -> Option<String> {
    let member = solid.strip_prefix(&owner.id)?.strip_prefix(':')?;
    let nested = owner
        .nested_poses
        .keys()
        .filter(|path| {
            member
                .strip_prefix(path.as_str())
                .is_some_and(|tail| tail.starts_with(':'))
        })
        .max_by_key(|path| path.len());
    Some(match nested {
        Some(path) => format!("{}:{path}", owner.id),
        None => owner.id.clone(),
    })
}

impl EngineState {
    /// Classify the resolved custom sources once per read. A shared source is
    /// withheld from both rows until its owner is made explicit.
    pub(super) fn custom_weld_fillers(&self) -> BTreeMap<&str, (&'static str, Option<&str>)> {
        let mut counts = BTreeMap::<&str, usize>::new();
        let links = self
            .weld_records
            .iter()
            .filter(|(_, record)| record.status == "CUSTOM")
            .filter_map(|(id, record)| Some((id.as_str(), record.custom_filler.as_deref()?)))
            .collect::<Vec<_>>();
        if links.is_empty() || self.run_pending() {
            return BTreeMap::new();
        }
        for (_, source) in &links {
            *counts.entry(source).or_default() += 1;
        }
        let tools = self.tool_bodies();
        links
            .into_iter()
            .map(|(id, source)| {
                let status = if !self.provenance.contains_key(source) {
                    ("CONSUMED", None)
                } else if tools.contains(source)
                    || self
                        .weld_records
                        .iter()
                        .any(|(weld, record)| record.beads > 0 && weld_owns_body(weld, source))
                {
                    ("INVALID_FILLER", None)
                } else if counts[source] > 1 {
                    ("DUPLICATE_FILLER", None)
                } else {
                    ("CUSTOM", Some(source))
                };
                (id, status)
            })
            .collect()
    }

    pub(super) fn weld_display_status(&self, id: &str, bodies: usize, view: View) -> &str {
        match self.weld_records.get(id) {
            _ if self.run_pending() => "PENDING",
            None => "UNRESOLVED",
            Some(record) if record.status == "ANNOTATION" && view == View::Prepared => "PREPARED",
            Some(record) if record.beads > 0 && bodies == 0 => "CONSUMED",
            Some(record) if record.beads > bodies => "PARTIAL",
            Some(record) => &record.status,
        }
    }

    /// The named entities that weld picks can address in the applied scene.
    fn weld_reference_kinds(&self) -> BTreeMap<&str, &'static str> {
        let mut kinds = BTreeMap::new();
        for (name, _) in &self.sketch_paths {
            kinds.insert(name.as_str(), "PATH");
        }
        for component in &self.assembly_components {
            kinds.insert(component.id.as_str(), "COMPONENT");
        }
        for name in self.provenance.keys() {
            kinds.insert(name.as_str(), "SOLID");
        }
        for solid in self.scene.solids() {
            kinds.insert(
                solid.name.as_str(),
                if solid.is_sketch { "PATH" } else { "SOLID" },
            );
            for face in &solid.faces {
                kinds.insert(face.name.as_str(), "FACE");
            }
            for edge in &solid.edges {
                kinds.insert(edge.name.as_str(), "EDGE");
            }
        }
        kinds
    }

    /// Weld transfer resolves every pick in the preparation before it builds any weld.
    pub fn weld_preparation_reference_kinds(&self) -> BTreeMap<&str, &'static str> {
        let welds = self
            .history
            .features()
            .iter()
            .filter(|feature| {
                brep_kernel::is_weld_type(feature["type"].as_str().unwrap_or_default())
            })
            .filter_map(|feature| feature["inputParams"]["id"].as_str())
            .collect::<BTreeSet<_>>();
        let mut kinds = self.weld_reference_kinds();
        kinds.retain(|name, _| {
            let namespace = name.split_once(':').map_or(*name, |(owner, _)| owner);
            !welds.contains(namespace)
                && !self
                    .entity_origin
                    .get(*name)
                    .is_some_and(|owner| welds.contains(owner.as_str()))
        });
        kinds
    }

    /// Measure every resident bead of each weld in mm³. A missing bead measurement makes the weld total unavailable.
    pub fn measure_weld_deposits(
        &self, welds: impl IntoIterator<Item = impl AsRef<str>>,
    ) -> BTreeMap<String, Result<f64, String>> {
        let joints: BTreeMap<_, _> = self.weld_joint_rows().into_iter()
            .map(|joint| (joint.id, joint.bodies)).collect();
        let handles = self.resident_solid_handles();
        welds.into_iter().map(|weld| {
            let weld = weld.as_ref();
            let volume = (|| {
                let bodies = joints.get(weld).filter(|bodies| !bodies.is_empty())
                    .ok_or_else(|| format!("{weld}: missing modeled deposited bead bodies"))?;
                let mut total = 0.0;
                for body in bodies {
                    let volume = bead_volume(&handles, body)
                        .ok_or_else(|| format!("{weld}: deposited volume unavailable for bead {body}"))?;
                    total += volume;
                }
                total.is_finite().then_some(total)
                    .ok_or_else(|| format!("{weld}: deposited volume is outside the supported range"))
            })();
            (weld.to_owned(), volume)
        }).collect()
    }

    /// Measure one independently verified double-groove deposit per row.
    pub fn measure_groove_opening_deposits<'a>(
        &self, rows: impl IntoIterator<Item = (&'a str, &'a str)>,
    ) -> BTreeMap<String, Result<f64, String>> {
        let mut rows = rows.into_iter().peekable();
        if rows.peek().is_none() {
            return BTreeMap::new();
        }
        let handles = self.resident_solid_handles();
        rows.map(|(feature, bead)| {
            let volume = self.double_groove_fill(feature)
                .filter(|pair| pair.opening.id == feature && (pair.opening.id == bead || pair.opposite.id == bead))
                .and_then(|_| bead_volume(&handles, bead))
                .ok_or_else(|| format!("{feature}: deposited volume unavailable for bead {bead}"));
            (bead.to_owned(), volume)
        }).collect()
    }

    /// Solved joint rows in model order, with named references and bead bodies.
    pub fn weld_joint_rows(&self) -> Vec<WeldJointRow> {
        self.project_weld_joint_rows(true)
    }

    /// The clash planner needs ownership and participants, with no scene-wide
    /// face, edge or drawing-callout index.
    pub(super) fn weld_clash_joints(&self) -> Vec<WeldJointRow> {
        self.project_weld_joint_rows(false)
    }

    fn project_weld_joint_rows(&self, details: bool) -> Vec<WeldJointRow> {
        let view = self.weldment_state().view;
        let pending = self.run_pending();
        // Final resident solid names from the applied run. A joint review
        // reads the same generation as the viewport without replaying history.
        let solids = &self.provenance;
        let custom_fillers = self.custom_weld_fillers();
        let kinds = details.then(|| self.weld_reference_kinds()).unwrap_or_default();
        let names: BTreeSet<&str> = solids.keys().map(String::as_str).collect();
        let owners = self.weld_occurrence_owners();
        let mut callouts = BTreeMap::<String, Vec<WeldJointCallout>>::new();
        let pmi = details.then(|| self.pmi_state_shared());
        for view in pmi.as_ref().into_iter().flat_map(|state| &state.views) {
            for annotation in &view.annotations {
                if annotation.kind == "weldCallout" && !annotation.id().is_empty() {
                    if let Some(id) = weld_callout_target(annotation) {
                        callouts
                            .entry(id.into())
                            .or_default()
                            .push(WeldJointCallout {
                                view: view.id.clone(),
                                annotation: annotation.id().into(),
                                enabled: annotation.enabled,
                            });
                    }
                }
            }
        }

        self.history
            .features()
            .iter()
            .filter_map(|feature| {
                let kind = feature["type"]
                    .as_str()
                    .filter(|kind| brep_kernel::is_weld_type(kind))?;
                let params = &feature["inputParams"];
                let id = params["id"].as_str()?;
                let custom = kind == "WELD.CUSTOM";
                let filler = custom_fillers.get(id);
                let mut bodies = if custom {
                    filler
                        .and_then(|(_, source)| *source)
                        .map(str::to_owned)
                        .into_iter()
                        .collect::<Vec<_>>()
                } else {
                    let prefix = format!("{id}:Bead");
                    names.get(id).into_iter().copied().chain(
                        names.range(prefix.as_str()..).copied().take_while(|name| name.starts_with(&prefix)),
                    ).map(str::to_owned).collect::<Vec<_>>()
                };
                bodies.sort();
                let status = filler
                    .map(|(status, _)| *status)
                    .unwrap_or_else(|| self.weld_display_status(id, bodies.len(), view))
                    .to_owned();
                let references = brep_kernel::reference_names(params.get(if custom {
                    "filler"
                } else {
                    "seam"
                }))
                .into_iter()
                .map(|name| {
                    let kind = if pending {
                        None
                    } else {
                        kinds.get(name.as_str()).copied()
                    };
                    WeldJointReference { name, kind }
                })
                .collect();
                let mut participants = Vec::new();
                let mut solved_faces = Vec::new();
                if !matches!(status.as_str(), "PENDING" | "SUPPRESSED" | "UNRESOLVED") {
                    if let Some(record) = self.weld_records.get(id) {
                        participants = record
                            .joints
                            .iter()
                            .map(|name| WeldJointParticipant {
                                solid: name.clone(),
                                occurrence_path: owners.get(name.as_str()).and_then(|owner| weld_occurrence_path(owner, name)),
                                present: solids.contains_key(name),
                            })
                            .collect();
                    }
                    if details {
                        let joints = self
                            .fillet_joints
                            .iter()
                            .chain(self.fillet_runs.iter().map(|run| &run.joint));
                        solved_faces = joints
                            .filter(|joint| joint.id == id)
                            .flat_map(|joint| joint.faces.iter())
                            .filter(|name| kinds.get(name.as_str()) == Some(&"FACE"))
                            .cloned()
                            .collect::<BTreeSet<_>>()
                            .into_iter()
                            .collect();
                    }
                } else {
                    bodies.clear();
                }
                Some(WeldJointRow {
                    id: id.into(),
                    kind: kind.into(),
                    status,
                    references,
                    participants,
                    solved_faces,
                    bodies,
                    callouts: callouts.remove(id).unwrap_or_default(),
                })
            })
            .collect()
    }

    pub(super) fn weld_occurrence_owners(&self) -> BTreeMap<&str, &crate::pipeline::ComponentSnapshot> {
        self.assembly_components.iter().rev()
            .flat_map(|component| component.solids.iter().map(move |solid| (solid.as_str(), component)))
            .collect()
    }

    /// The projected weld callouts of a placement and the current welds they name.
    pub fn welds_on_sheet_view(&self, sheet: &str, placement: &str) -> Vec<(String, String)> {
        if self.run_pending() {
            return Vec::new();
        }
        let Some(drawing) = self.sheet_drawing_cached(sheet) else {
            return Vec::new();
        };
        let Some(placed) = drawing.views.iter().find(|view| view.id == placement) else {
            return Vec::new();
        };
        self.welds_on_projected_view(placed)
    }

    pub(super) fn welds_on_projected_view(&self, placed: &crate::sheets::project::ViewDrawing) -> Vec<(String, String)> {
        if self.run_pending() {
            return Vec::new();
        }
        let pmi = self.pmi_state_shared();
        let Some(view) = pmi.find_view(&placed.view) else {
            return Vec::new();
        };
        placed
            .annotations
            .iter()
            .filter(|annotation| annotation.kind == "weldCallout")
            .filter_map(|drawn| {
                let annotation = view
                    .annotations
                    .iter()
                    .find(|annotation| annotation.enabled && annotation.id() == drawn.id)?;
                let weld = weld_callout_target(annotation)?;
                let index = self.history.index_of(weld)?;
                self.history
                    .feature_type(index)
                    .is_some_and(|kind| brep_kernel::is_weld_type(&kind))
                    .then(|| (drawn.id.clone(), weld.to_owned()))
            })
            .collect()
    }

    /// The accent belongs to the currently selected placement's live projection.
    pub fn sheet_selected_weld_callout(&self) -> Option<&str> {
        let callout = self.sheet_weld_callout.as_deref()?;
        let placement = self.sheet_selected_object.as_deref()?;
        let drawing = self.sheet_drawing_cached(self.sheet_open()?)?;
        let view = drawing.views.iter().find(|view| view.id == placement)?;
        view.annotations
            .iter()
            .any(|annotation| annotation.kind == "weldCallout" && annotation.id == callout)
            .then_some(callout)
    }

    pub fn show_weld_on_sheet(
        &mut self,
        weld: &str,
        sheet: &str,
        placement: &str,
        annotation: &str,
    ) -> Result<(), String> {
        if self.run_pending() {
            return Err("Finish rebuilding before opening a weld drawing link".into());
        }
        if !self.sheet_project(sheet) {
            return Err(format!("No drawing sheet '{sheet}'"));
        }
        let found = self
            .welds_on_sheet_view(sheet, placement)
            .iter()
            .any(|(callout, owner)| callout == annotation && owner == weld);
        if !found {
            return Err(format!(
                "Weld '{weld}' callout '{annotation}' is not drawn in '{placement}' on '{sheet}'"
            ));
        }
        self.sheet_set_open(Some(sheet))?;
        self.settings.workbench = "drawing".into();
        self.sheet_set_object_open(Some(placement));
        self.sheet_weld_callout = Some(annotation.to_owned());
        Ok(())
    }

    pub fn review_weld_from_sheet(
        &mut self,
        placement: &str,
        annotation: &str,
    ) -> Result<(), String> {
        let sheet = self.sheet_open().ok_or("Open the drawing sheet first")?;
        let (_, weld) = self
            .welds_on_sheet_view(sheet, placement)
            .into_iter()
            .find(|(callout, _)| callout == annotation)
            .ok_or_else(|| format!("Weld callout '{annotation}' is not drawn in '{placement}'"))?;
        if !self.select_weld_joint(&weld) {
            return Err(format!("Cannot select weld '{weld}'"));
        }
        self.sheet_set_open(None)?;
        self.sheet_set_object_open(None);
        self.settings.workbench = "welding".into();
        Ok(())
    }

    pub fn weld_joint_selected(&self, id: &str) -> bool {
        if let Some(annotation) = self.pmi_selected_annotation() {
            if let Some((_, callout)) = self.pmi_state_shared().find_annotation(annotation) {
                if callout.kind == "weldCallout" {
                    return weld_callout_target(callout) == Some(id);
                }
            }
        }
        if let Some(feature) = self.selected_feature() {
            return feature == id;
        }
        if let Some(source) = self
            .weld_records
            .get(id)
            .and_then(|record| record.custom_filler.as_deref())
        {
            return self.emphasis.selected_solids.contains(source)
                || self.scene.solid(source).is_some_and(|solid| {
                    solid
                        .faces
                        .iter()
                        .any(|face| self.emphasis.selected_faces.contains(&face.name))
                        || solid
                            .edges
                            .iter()
                            .any(|edge| self.emphasis.selected_edges.contains(&edge.name))
                });
        }
        let picked_body = self
            .emphasis
            .selected_solids
            .iter()
            .any(|name| weld_owns_body(id, name));
        let picked_face = self
            .emphasis
            .selected_faces
            .iter()
            .chain(self.emphasis.selected_edges.iter())
            .any(|name| {
                self.entity_origin
                    .get(name)
                    .is_some_and(|owner| owner == id)
            });
        picked_body || picked_face
    }
}
