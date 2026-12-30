use super::EngineState;
use crate::camera::Aabb;
use crate::scene::{DisplayMesh, SolidDisplay};
use brep_kernel::{Mesh, MeshChordAudit, Numbers, MAX_EXPORT_MESH_TRIANGLES};
use serde::Serialize;
use std::collections::HashMap;

/// Tessellation used by STL, OBJ, GLB and 3MF. Current exports the scene's
/// existing output mesh. The other choices mesh the document's exact bodies.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum MeshExportQuality {
    #[default]
    Current,
    Draft,
    Fine,
    ExtraFine,
    Custom { chord_mm: f64, angle_degrees: f64 },
}

impl MeshExportQuality {
    pub fn validate(self) -> Result<(), String> {
        if let Self::Custom { chord_mm, angle_degrees } = self {
            if !(chord_mm.is_finite() && chord_mm > 0.0) {
                return Err("mesh export chord tolerance must be positive and finite (mm)".into());
            }
            if !(angle_degrees.is_finite() && angle_degrees > 0.0 && angle_degrees <= 180.0) {
                return Err("mesh export angle must be greater than zero and at most 180 degrees".into());
            }
        }
        Ok(())
    }

    fn tolerances(self, diagonal: f64) -> Option<(f64, f64)> {
        let (fraction, floor, cap, degrees) = match self {
            Self::Current => return None,
            Self::Draft => (0.001, 0.005, 0.50, 20.0_f64),
            Self::Fine => (0.00025, 0.001, 0.15, 10.0_f64),
            Self::ExtraFine => (0.00005, 0.00025, 0.05, 5.0_f64),
            Self::Custom { chord_mm, angle_degrees } => return Some((chord_mm, angle_degrees)),
        };
        Some(((diagonal * fraction).clamp(floor, cap), degrees))
    }
}

#[derive(Clone, Copy)]
pub enum MeshExportKind {
    Stl,
    StlAscii,
    Obj,
    Glb,
    ThreeMf,
    ThreeMfBambu,
}

impl MeshExportKind {
    /// The numbers its writer puts down for the positions it is given.
    pub(super) fn numbers(self) -> Numbers {
        match self {
            Self::Obj => Numbers::Double,
            Self::Stl | Self::StlAscii | Self::Glb | Self::ThreeMf | Self::ThreeMfBambu => Numbers::Single,
        }
    }
}

pub enum MeshExportPayload {
    Text(String),
    Bytes(Vec<u8>),
}

/// One-sided positional audit of the mesh supplied to a file writer.
#[derive(Debug, Serialize)]
pub struct MeshExportAccuracy {
    pub scope: &'static str,
    pub chord_mm: f64,
    pub requested_angle_degrees: f64,
    pub triangles: usize,
    pub proved: usize,
    pub unresolved: usize,
    pub proven_misses: usize,
    pub bodies: Vec<ExportBodyAccuracy>,
}

#[derive(Debug, Serialize)]
pub struct ExportBodyAccuracy {
    pub name: String,
    pub triangles: usize,
    pub proved: usize,
    pub unresolved: usize,
    pub proven_misses: usize,
    pub source: &'static str,
    pub max_proved_bound_mm: Option<f64>,
    pub worst_miss: Option<ExportChordMiss>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub audit_error: Option<String>,
}

#[derive(Debug, Serialize)]
pub struct ExportChordMiss {
    pub face_id: u64,
    pub face_index: usize,
    pub triangle_index: usize,
    pub point_mm: [f64; 3],
    pub lower_bound_mm: f64,
}

impl MeshExportAccuracy {
    fn new(chord_mm: f64, requested_angle_degrees: f64) -> Self {
        Self {
            scope: "prepared_mesh",
            chord_mm,
            requested_angle_degrees,
            triangles: 0,
            proved: 0,
            unresolved: 0,
            proven_misses: 0,
            bodies: Vec::new(),
        }
    }

    fn add_body(&mut self, body: &ExportMeshBody<'_>, audit: Option<Result<MeshChordAudit, String>>) {
        let triangles = body.mesh.indices.len() / 3;
        let mut row = ExportBodyAccuracy {
            name: body.name.to_owned(),
            triangles,
            proved: 0,
            unresolved: triangles,
            proven_misses: 0,
            source: if audit.is_some() { "exact_brep" } else { "authored_mesh" },
            max_proved_bound_mm: None,
            worst_miss: None,
            audit_error: None,
        };
        match audit {
            Some(Ok(audit)) => {
                row.proved = audit.proved;
                row.unresolved = audit.unresolved;
                row.proven_misses = audit.misses;
                row.max_proved_bound_mm = audit.faces.iter()
                    .filter_map(|face| face.max_proved_bound)
                    .reduce(f64::max);
                row.worst_miss = audit.faces.iter()
                    .filter_map(|face| face.worst_miss.as_ref().map(|miss| (face, miss)))
                    .max_by(|(_, a), (_, b)| a.lower_bound.total_cmp(&b.lower_bound))
                    .map(|(face, miss)| ExportChordMiss {
                        face_id: face.face_id,
                        face_index: face.face_index,
                        triangle_index: miss.triangle_index,
                        point_mm: miss.point,
                        lower_bound_mm: miss.lower_bound,
                    });
            }
            Some(Err(error)) => row.audit_error = Some(error),
            None => {}
        }
        self.triangles += row.triangles;
        self.proved += row.proved;
        self.unresolved += row.unresolved;
        self.proven_misses += row.proven_misses;
        self.bodies.push(row);
    }

    pub fn summary(&self) -> String {
        format!(
            "Chord check of prepared mesh ({} mm) · {} proved, {} unresolved, {} proven misses · requested angle {}°",
            self.chord_mm, self.proved, self.unresolved, self.proven_misses, self.requested_angle_degrees,
        )
    }
}

/// A finished mesh export with what is said about it.
struct PreparedExport<'a> {
    bodies: Vec<ExportMeshBody<'a>>,
    notes: Vec<String>,
    report: Option<MeshExportAccuracy>,
}

pub(super) struct ExportMeshBody<'a> {
    pub(super) name: &'a str,
    pub(super) mesh: Mesh,
    pub(super) face_names: Vec<String>,
}

impl EngineState {
    pub(super) fn mesh_export_bodies(
        &self,
        quality: MeshExportQuality,
        numbers: Numbers,
    ) -> Result<Vec<ExportMeshBody<'_>>, String> {
        self.prepare_mesh_export::<false>(quality, numbers).map(|made| made.bodies)
    }

    /// The bodies of a mesh file and its notices, one a body with a face whose triangles do not have its area.
    pub(super) fn noted_mesh_export_bodies(
        &self,
        quality: MeshExportQuality,
        numbers: Numbers,
    ) -> Result<(Vec<ExportMeshBody<'_>>, Vec<String>), String> {
        self.prepare_mesh_export::<false>(quality, numbers).map(|made| (made.bodies, made.notes))
    }

    pub(super) fn audited_mesh_export_bodies(
        &self,
        quality: MeshExportQuality,
        numbers: Numbers,
    ) -> Result<(Vec<ExportMeshBody<'_>>, MeshExportAccuracy, Vec<String>), String> {
        let made = self.prepare_mesh_export::<true>(quality, numbers)?;
        Ok((made.bodies, made.report.expect("explicit audited mesh export"), made.notes))
    }

    fn prepare_mesh_export<const AUDIT: bool>(
        &self,
        quality: MeshExportQuality,
        numbers: Numbers,
    ) -> Result<PreparedExport<'_>, String> {
        self.export_ready()?;
        quality.validate()?;
        let tools = self.tool_bodies();
        let bodies: Vec<_> = self.scene.solids().iter()
            .filter(|body| !tools.contains(&body.name))
            .collect();
        if quality == MeshExportQuality::Current {
            if AUDIT {
                return Err("mesh export chord check requires an explicit quality preset".into());
            }
            // The meshes on screen carry their notices; a mesh of another quality is judged by itself below.
            let mut notes = Vec::new();
            let bodies = bodies.into_iter().map(|body| {
                let (prepared, refused) = display_body(body, numbers);
                notes.extend(body.drawn_off.clone());
                notes.extend(refused.then(|| picture_refused_note(&body.name)));
                notes.extend(nothing_left_note(&prepared, numbers));
                prepared
            }).collect();
            return Ok(PreparedExport { bodies, notes, report: None });
        }
        let mut bounds = Aabb::empty();
        for body in &bodies {
            bounds.union(&body.bbox);
        }
        let diagonal = if bounds.is_empty() {
            0.0
        } else {
            let [x, y, z] = bounds.size();
            x.hypot(y).hypot(z)
        };
        let (chord, angle_degrees) = quality.tolerances(diagonal).expect("explicit export quality");
        let angle = angle_degrees.to_radians();
        let mut report = AUDIT.then(|| MeshExportAccuracy::new(chord, angle_degrees));
        let handles: HashMap<_, _> = if bodies.iter().any(|body| body.source_handle != 0) {
            if self.run_pending() {
                return Err("mesh export needs the current geometry; wait for recompute".into());
            }
            // Display handles may belong to a different runner thread. The
            // same resident replay used by STEP rebuilds the active document
            // on this thread with the assembly's solved placements.
            let request = serde_json::from_value(self.run_request_value())
                .map_err(|e| format!("mesh export history request: {e}"))?;
            self.plugin_resident_handles(&request)?.into_iter().collect()
        } else {
            HashMap::new()
        };
        let mut count = 0;
        let mut result = Vec::with_capacity(bodies.len());
        let mut notes = Vec::new();
        for body in bodies {
            let (prepared, exact) = if body.source_handle == 0 {
                // The board, planar sketches and other authored triangle-only
                // bodies have no exact carrier to sample.
                let (prepared, refused) = display_body(body, numbers);
                notes.extend(refused.then(|| picture_refused_note(&body.name)));
                (prepared, None)
            } else {
                let handle = handles.get(&body.name)
                    .ok_or_else(|| format!("mesh export: exact geometry for '{}' is unavailable", body.name))?;
                let solid = brep_kernel::registered_solid_clone(*handle)?;
                let brep_kernel::ExportPicture { mesh, capture, picture_refused } =
                    brep_kernel::tessellate_brep_picture_for_export(&solid, chord, angle, numbers, AUDIT)
                        .map_err(|e| format!("mesh export of '{}': {e}", body.name))?;
                notes.extend(picture_refused.then(|| picture_refused_note(&body.name)));
                let face_names: Vec<String> = solid.shells.iter().flat_map(|shell| &shell.faces)
                    .map(|face| face.name.clone().unwrap_or_default()).collect();
                let off = brep_kernel::faces_drawn_off(&solid, &mesh, chord).unwrap_or_default();
                notes.extend(crate::pipeline::drawn_off_note(
                    &body.name, &off, |at| face_names.get(at).map(String::as_str),
                ));
                let prepared = ExportMeshBody { name: &body.name, mesh, face_names };
                (prepared, capture.map(|uvs| (solid, uvs)))
            };
            notes.extend(nothing_left_note(&prepared, numbers));
            count += prepared.mesh.indices.len() / 3;
            if count > MAX_EXPORT_MESH_TRIANGLES {
                return Err("mesh export exceeds the 2,000,000-triangle limit; choose a coarser export quality".into());
            }
            if let Some(report) = report.as_mut() {
                let audit = exact.map(|(solid, capture)| capture.audit(&solid, &prepared.mesh, chord));
                report.add_body(&prepared, audit);
            }
            result.push(prepared);
        }
        Ok(PreparedExport { bodies: result, notes, report })
    }
}

/// The notice for a body whose corrected mesh did not hold, so that the file has the uncorrected one.
fn picture_refused_note(solid: &str) -> String {
    format!("{solid}: a corrected mesh was made but did not pass its check, so the file has the ordinary mesh.")
}

/// The notice for a body of which no triangle with an area is left in a file with these numbers.
fn nothing_left_note(body: &ExportMeshBody<'_>, numbers: Numbers) -> Option<String> {
    let written = brep_kernel::Written::of(&body.mesh, numbers)?;
    (written.left == 0 && written.flat > 0)
        .then(|| format!("{}: at its size and place no triangle with an area is left in the precision of this file, so the file does not show it.", body.name))
}

/// The display's body for a file, and whether its picture was refused: judged here, on the numbers and at the place the file has.
fn display_body(body: &SolidDisplay, numbers: Numbers) -> (ExportMeshBody<'_>, bool) {
    let mesh = wide_mesh(&body.mesh);
    let picture = body.picture.as_ref().map(|view| (wide_mesh(&view.mesh), view.points));
    let refused = body.picture_refused
        || picture.as_ref().is_some_and(|(picture, points)| !brep_kernel::picture_holds(picture, &mesh, numbers, *points));
    let mesh = picture.filter(|_| !refused).map_or(mesh, |(picture, _)| picture);
    let face_names = body.faces.iter().map(|face| face.name.clone()).collect();
    (ExportMeshBody { name: &body.name, mesh, face_names }, refused)
}

fn wide_mesh(display: &DisplayMesh) -> Mesh {
    let DisplayMesh { positions, normals, indices, face_ids } = display;
    let mut mesh = Mesh::default();
    for (position, normal) in positions.iter().zip(normals) {
        mesh.positions.extend(position.iter().map(|value| f64::from(*value)));
        mesh.normals.extend(normal.iter().map(|value| f64::from(*value)));
    }
    mesh.indices.clone_from(indices);
    mesh.face_ids.clone_from(face_ids);
    mesh
}
