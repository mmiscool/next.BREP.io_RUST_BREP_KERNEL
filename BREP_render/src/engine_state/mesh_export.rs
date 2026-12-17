use super::EngineState;
use crate::camera::Aabb;
use crate::scene::{DisplayMesh, SolidDisplay};
use brep_kernel::{Mesh, MeshChordAudit, MAX_EXPORT_MESH_TRIANGLES};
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

pub(super) struct ExportMeshBody<'a> {
    pub(super) name: &'a str,
    pub(super) mesh: Mesh,
    pub(super) face_names: Vec<String>,
}

impl EngineState {
    pub(super) fn mesh_export_bodies(
        &self,
        quality: MeshExportQuality,
    ) -> Result<Vec<ExportMeshBody<'_>>, String> {
        self.prepare_mesh_export::<false>(quality).map(|(bodies, _)| bodies)
    }

    pub(super) fn audited_mesh_export_bodies(
        &self,
        quality: MeshExportQuality,
    ) -> Result<(Vec<ExportMeshBody<'_>>, MeshExportAccuracy), String> {
        let (bodies, report) = self.prepare_mesh_export::<true>(quality)?;
        Ok((bodies, report.expect("explicit audited mesh export")))
    }

    fn prepare_mesh_export<const AUDIT: bool>(
        &self,
        quality: MeshExportQuality,
    ) -> Result<(Vec<ExportMeshBody<'_>>, Option<MeshExportAccuracy>), String> {
        self.plugin_export_ready()?;
        quality.validate()?;
        let tools = self.tool_bodies();
        let bodies: Vec<_> = self.scene.solids().iter()
            .filter(|body| !tools.contains(&body.name))
            .collect();
        if quality == MeshExportQuality::Current {
            if AUDIT {
                return Err("mesh export chord check requires an explicit quality preset".into());
            }
            return Ok((bodies.into_iter().map(display_body).collect(), None));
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
        for body in bodies {
            let (prepared, exact) = if body.source_handle == 0 {
                // The board, planar sketches and other authored triangle-only
                // bodies have no exact carrier to sample.
                (display_body(body), None)
            } else {
                let handle = handles.get(&body.name)
                    .ok_or_else(|| format!("mesh export: exact geometry for '{}' is unavailable", body.name))?;
                let solid = brep_kernel::registered_solid_clone(*handle)?;
                let (mesh, captured) = if AUDIT {
                    brep_kernel::tessellate_brep_for_audited_export(&solid, chord, angle)
                        .map(|(mesh, captured)| (mesh, Some(captured)))
                } else {
                    brep_kernel::tessellate_brep_for_export(&solid, chord, angle)
                        .map(|mesh| (mesh, None))
                }.map_err(|e| format!("mesh export of '{}': {e}", body.name))?;
                let face_names = solid.shells.iter().flat_map(|shell| &shell.faces)
                    .map(|face| face.name.clone().unwrap_or_default()).collect();
                let prepared = ExportMeshBody { name: &body.name, mesh, face_names };
                (prepared, captured.map(|uvs| (solid, uvs)))
            };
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
        Ok((result, report))
    }
}

fn display_body(body: &SolidDisplay) -> ExportMeshBody<'_> {
    let DisplayMesh { positions, normals, indices, face_ids } = &body.mesh;
    let mut mesh = Mesh::default();
    for (position, normal) in positions.iter().zip(normals) {
        mesh.positions.extend(position.iter().map(|value| f64::from(*value)));
        mesh.normals.extend(normal.iter().map(|value| f64::from(*value)));
    }
    mesh.indices.clone_from(indices);
    mesh.face_ids.clone_from(face_ids);
    let face_names = body.faces.iter().map(|face| face.name.clone()).collect();
    ExportMeshBody { name: &body.name, mesh, face_names }
}
