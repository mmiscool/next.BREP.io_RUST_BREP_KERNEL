use super::rectangle::{CircularDirection, SectorRectangle};
use super::*;
use brep_geometry::env_read::Mode;
use brep_geometry::{
    partial_cone_torus_output_mode, partial_cylinder_output_mode, recognize_partial_cone_torus,
    recognize_partial_cylinder, revolution_structure, NurbsSurface, PartialConeTorus,
    PartialConeTorusKind, PartialCylinder, RevolutionFrame, Vec2,
};

/// Alternate geometry for the on-screen viewport. The shared native mesh
/// remains the source for exports, drawing and player snapshots.
#[derive(Clone, Debug)]
pub struct PartialRevolutionDisplay {
    pub mesh: Mesh,
    pub edges: Vec<(u64, Vec<Vec3>)>,
}

pub type PartialCylinderDisplay = PartialRevolutionDisplay;

/// The ordinary display mesh with its edge lines, which calculations read too, and
/// its optional viewport alternate.
pub struct ViewportTessellation {
    pub mesh: Mesh,
    pub viewport: Option<PartialRevolutionDisplay>,
    pub ordinary_edges: Vec<(u64, Vec<Vec3>)>,
    /// `mesh` drawn as a picture (`MeshPurpose::Picture`), only where a cure changes it. On a screen `viewport` goes before it.
    pub picture: Option<PartialRevolutionDisplay>,
    /// The cures changed the mesh, but it did not hold: `mesh` is all there is.
    pub picture_refused: bool,
}

pub fn tessellate_with_revolution_viewport(
    solid: &BrepSolid,
    chord: f64,
) -> Result<ViewportTessellation, String> {
    tessellate_viewport(solid, chord, Mode::Off)
}

/// Display payload for a resident body in the interactive viewport.
pub fn tessellate_native_viewport(
    solid: &BrepSolid,
    chord: f64,
) -> Result<ViewportTessellation, String> {
    tessellate_viewport(solid, chord, crate::mode_switch!("BREP_PARTIAL_SPLINE_VIEWPORT", true))
}

/// The question's mesh, and beside it the picture where a cure makes one that holds.
fn tessellate_viewport(solid: &BrepSolid, chord: f64, spline_mode: Mode) -> Result<ViewportTessellation, String> {
    let today = draw_viewport(solid, chord, spline_mode, MeshPurpose::Question)?;
    if !super::purpose::any_cure() {
        return Ok(today);
    }
    let refused = |today: ViewportTessellation| ViewportTessellation { picture_refused: true, ..today };
    let Ok(drawn) = draw_viewport(solid, chord, spline_mode, MeshPurpose::Picture) else { return Ok(refused(today)) };
    let picture = if same_mesh(&drawn.mesh, &today.mesh) {
        None
    } else if picture_holds(&drawn.mesh, &today.mesh, Numbers::Single, None) {
        Some(PartialRevolutionDisplay { mesh: drawn.mesh, edges: drawn.ordinary_edges })
    } else {
        return Ok(refused(today));
    };
    let holds = drawn.viewport.as_ref().is_none_or(|view| {
        let known = today.viewport.as_ref().map_or(&today.mesh, |known| &known.mesh);
        same_mesh(&view.mesh, known) || picture_holds(&view.mesh, known, Numbers::Single, None)
    });
    let viewport = match (holds, &picture) {
        (true, _) => drawn.viewport,
        (false, Some(_)) => None,
        (false, None) => today.viewport,
    };
    Ok(ViewportTessellation { viewport, picture, ..today })
}

fn draw_viewport(solid: &BrepSolid, chord: f64, spline_mode: Mode, purpose: MeshPurpose) -> Result<ViewportTessellation, String> {
    if !(chord > 0.0 && chord.is_finite()) {
        return Err("tessellate_brep_watertight: chord tolerance must be positive".into());
    }
    let cylinder_mode = partial_cylinder_output_mode();
    let cone_torus_mode = partial_cone_torus_output_mode();
    let reuse = (cylinder_mode == Mode::On
        || (spline_mode == Mode::On
            && solid.shells.iter().flat_map(|shell| &shell.faces)
                .any(|face| spline_frame(&face.surface).is_some())))
        && cone_torus_mode != Mode::Check
        && crate::switch!(live "BREP_PARTIAL_CYLINDER_REUSE", true);
    let ordinary_samples = sample_all_edges(solid, chord)?;
    let mut ordinary_parts = Vec::new();
    let mesh = orient::tessellate_with_parts(
        solid,
        chord,
        purpose,
        Some(&ordinary_samples),
        None,
        None,
        reuse.then_some(stride_encode::DisplayFaceParts::Keep(&mut ordinary_parts)),
    )?;
    let viewport = display(
        solid,
        chord,
        purpose,
        &mesh,
        cylinder_mode,
        cone_torus_mode,
        spline_mode,
        reuse.then_some(OrdinaryDisplay { samples: &ordinary_samples, parts: &ordinary_parts }),
    );
    let ordinary_edges = stride_encode::edge_polylines(solid, ordinary_samples);
    Ok(ViewportTessellation { mesh, viewport, ordinary_edges, picture: None, picture_refused: false })
}

pub fn partial_cylinder_display(
    solid: &BrepSolid,
    chord: f64,
    legacy: &Mesh,
) -> Option<PartialCylinderDisplay> {
    display(
        solid,
        chord,
        MeshPurpose::Question,
        legacy,
        partial_cylinder_output_mode(),
        Mode::Off,
        Mode::Off,
        None,
    )
}

pub fn partial_revolution_display(
    solid: &BrepSolid,
    chord: f64,
    legacy: &Mesh,
) -> Option<PartialRevolutionDisplay> {
    display(
        solid,
        chord,
        MeshPurpose::Question,
        legacy,
        partial_cylinder_output_mode(),
        partial_cone_torus_output_mode(),
        Mode::Off,
        None,
    )
}

/// The proved sectors offer the same shared-edge mesh to an explicit export,
/// with the export's scoped angle and no dependency on the viewport switches.
pub(super) fn export_revolution_mesh(solid: &BrepSolid, chord: f64, purpose: MeshPurpose) -> Option<Mesh> {
    display(solid, chord, purpose, &Mesh::default(), Mode::On, Mode::On, Mode::Off, None)
        .map(|result| result.mesh)
}

enum Carrier {
    Cylinder(PartialCylinder),
    ConeTorus(PartialConeTorus),
    Spline(RevolutionFrame),
}

impl Carrier {
    fn radius(&self) -> f64 {
        match self {
            Self::Cylinder(cylinder) => cylinder.radius,
            Self::ConeTorus(carrier) => match carrier.kind {
                PartialConeTorusKind::Cone {
                    radius0, radius1, ..
                } => {
                    let smaller = radius0.min(radius1);
                    if smaller > 0.0 {
                        smaller
                    } else {
                        radius0.max(radius1)
                    }
                }
                PartialConeTorusKind::Torus { major, minor, .. } => minor.min(major - minor),
            },
            Self::Spline(_) => 0.0,
        }
    }

    fn frame(&self) -> &RevolutionFrame {
        match self {
            Self::Cylinder(cylinder) => &cylinder.frame,
            Self::ConeTorus(carrier) => &carrier.frame,
            Self::Spline(frame) => frame,
        }
    }

    fn torus_major_radius(&self) -> Option<f64> {
        match self {
            Self::ConeTorus(PartialConeTorus {
                kind: PartialConeTorusKind::Torus { major, .. },
                ..
            }) => Some(*major),
            _ => None,
        }
    }

    fn check_label(&self) -> &str {
        match self {
            Self::Cylinder(_) => "partial-cylinder",
            Self::ConeTorus(_) => "partial-cone-torus",
            Self::Spline(_) => "partial-spline",
        }
    }
}

pub(super) enum DisplayFaceBudget {
    Cylinder { chord: f64, ruled_band: bool },
    Sector(SectorRectangle),
    Spline(super::triangulate::AzimuthCap),
}

struct FaceProposal {
    index: usize,
    face_id: u64,
    mode: Mode,
    budget: DisplayFaceBudget,
    carrier: Carrier,
}

struct OrdinaryDisplay<'a> {
    samples: &'a HashMap<u64, EdgeSamples>,
    parts: &'a [Mesh],
}

fn display(
    solid: &BrepSolid,
    chord: f64,
    purpose: MeshPurpose,
    legacy: &Mesh,
    cylinder_mode: Mode,
    cone_torus_mode: Mode,
    spline_mode: Mode,
    ordinary: Option<OrdinaryDisplay<'_>>,
) -> Option<PartialRevolutionDisplay> {
    if cylinder_mode == Mode::Off && cone_torus_mode == Mode::Off && spline_mode == Mode::Off {
        return None;
    }
    let faces = || solid.shells.iter().flat_map(|shell| &shell.faces);
    let angular_chord = 2.0 * (angular_cap_radians() / 4.0).sin().powi(2);
    let proposals: Vec<_> = faces()
        .enumerate()
        .filter_map(|(index, face)| {
            let cylinder = if cylinder_mode != Mode::Off {
                recognize_partial_cylinder(&face.surface)
            } else {
                None
            };
            let sector = || {
                (cone_torus_mode != Mode::Off).then(|| recognize_partial_cone_torus(&face.surface)).flatten()
            };
            let (mode, carrier, budget) = if let Some(cylinder) = cylinder {
                let budget = DisplayFaceBudget::Cylinder {
                    chord: chord.min(cylinder.radius * angular_chord),
                    ruled_band: cylinder.angular_is_u && face.loops.len() == 1,
                };
                (cylinder_mode, Carrier::Cylinder(cylinder), budget)
            } else if let Some(carrier) = sector() {
                let budget = DisplayFaceBudget::Sector(SectorRectangle {
                    directions: sector_directions(&carrier, face),
                    carrier: carrier.clone(),
                });
                (cone_torus_mode, Carrier::ConeTorus(carrier), budget)
            } else {
                if spline_mode == Mode::Off {
                    return None;
                }
                let frame = spline_frame(&face.surface)?;
                let cap = angular_cap_radians();
                let criterion = super::triangulate::AzimuthCap::new(&frame, cap);
                let carrier = Carrier::Spline(frame);
                if face_angles(legacy, index as u32, &carrier).1 <= cap + 1e-12 {
                    return None;
                }
                (spline_mode, carrier, DisplayFaceBudget::Spline(criterion))
            };
            Some(FaceProposal {
                index,
                face_id: face.id,
                mode,
                budget,
                carrier,
            })
        })
        .collect();
    let build = |include_check: bool, include_splines: bool| {
        let mut edge_chords = HashMap::<u64, f64>::new();
        let mut circular_edges = HashSet::new();
        let mut face_budgets: Vec<_> = (0..faces().count()).map(|_| None).collect();
        let mut proposed = proposals
            .iter()
            .filter(|p| p.mode == Mode::On || include_check)
            .filter(|p| include_splines || !matches!(p.budget, DisplayFaceBudget::Spline(_)))
            .peekable();
        for (index, face) in faces().enumerate() {
            let Some(proposal) = proposed.next_if(|p| p.index == index) else {
                continue;
            };
            face_budgets[index] = Some(&proposal.budget);
            for coedge in face.loops.iter().flat_map(|lp| &lp.coedges) {
                let local = match &proposal.budget {
                    DisplayFaceBudget::Cylinder { chord, .. } => Some(*chord),
                    DisplayFaceBudget::Sector(sector) => {
                        sector_edge_radius(&sector.carrier, face, coedge).map(|radius| {
                            circular_edges.insert(coedge.edge_id);
                            chord.min(radius * angular_chord)
                        })
                    }
                    DisplayFaceBudget::Spline(_) => {
                        circular_trim_radius(proposal.carrier.frame(), 0, None, face, coedge).map(|radius| {
                            circular_edges.insert(coedge.edge_id);
                            chord.min(radius * angular_chord)
                        })
                    }
                };
                if let Some(local) = local {
                    edge_chords
                        .entry(coedge.edge_id)
                        .and_modify(|chord| *chord = chord.min(local))
                        .or_insert(local);
                }
            }
        }
        let samples = edge_sampling::sample_display_edges(
            solid, chord, Some(&edge_chords), Some(&circular_edges),
            ordinary.as_ref().map(|base| base.samples),
        )?;
        let mesh = if let Some(base) = &ordinary {
            // Every edge outside the overrides retains its ordinary samples.
            let changed_edges: HashSet<_> = edge_chords.keys().copied().filter(|id| {
                !base.samples.get(id).zip(samples.get(id)).is_some_and(|(a, b)| a.same_bits(b))
            }).collect();
            let remesh: Vec<_> = faces().zip(&face_budgets).map(|(face, budget)| {
                let changed_budget = match budget {
                    Some(DisplayFaceBudget::Cylinder { chord: local, ruled_band: false }) => {
                        local.to_bits() != chord.to_bits()
                    }
                    Some(_) => true,
                    None => false,
                };
                changed_budget || face.loops.iter().flat_map(|record| &record.coedges)
                    .any(|coedge| changed_edges.contains(&coedge.edge_id))
            }).collect();
            orient::tessellate_with_parts(
                solid, chord, purpose, Some(&samples), Some(&face_budgets), None,
                Some(stride_encode::DisplayFaceParts::Reuse {
                    ordinary: base.parts, remesh: &remesh, finished: legacy,
                }),
            )?
        } else {
            orient::tessellate_with_samples(solid, chord, purpose, Some(&samples), Some(&face_budgets))?
        };
        if include_splines && spline_mode != Mode::Off {
            for proposal in proposals.iter().filter(|p| p.mode == Mode::On || include_check) {
                if matches!(proposal.budget, DisplayFaceBudget::Spline(_)) {
                    let (triangles, angle, _) = face_angles(&mesh, proposal.index as u32, &proposal.carrier);
                    if triangles == 0 || angle > angular_cap_radians() + 1e-12 {
                        return Err(format!("spline revolution face {} exceeds the angular cap ({:.3} deg)",
                            proposal.face_id, angle.to_degrees()));
                    }
                }
            }
        }
        Ok::<_, String>(PartialRevolutionDisplay {
            mesh,
            edges: stride_encode::edge_polylines(solid, samples),
        })
    };
    let selected = proposals
        .iter()
        .any(|proposal| proposal.mode == Mode::On)
        .then(|| {
            build(false, true).ok().or_else(|| {
                (spline_mode == Mode::On
                    && proposals.iter().any(|p| matches!(p.budget, DisplayFaceBudget::Spline(_)))
                    && proposals.iter().any(|p| p.mode == Mode::On && !matches!(p.budget, DisplayFaceBudget::Spline(_))))
                    .then(|| build(false, false).ok())
                    .flatten()
            })
        })
        .flatten();
    if proposals
        .iter()
        .any(|proposal| proposal.mode == Mode::Check)
    {
        match build(true, true) {
            Ok(candidate) => {
                let previous = selected.as_ref().map_or(legacy, |display| &display.mesh);
                for proposal in proposals.iter().filter(|p| p.mode == Mode::Check) {
                    let old = face_angles(previous, proposal.index as u32, &proposal.carrier);
                    let new =
                        face_angles(&candidate.mesh, proposal.index as u32, &proposal.carrier);
                    eprintln!(
                        "{} display face={} triangles={}->{} angle_deg={:.6}->{:.6} meridian_deg={:.6}->{:.6}",
                        proposal.carrier.check_label(), proposal.face_id, old.0, new.0,
                        old.1.to_degrees(), new.1.to_degrees(), old.2.to_degrees(), new.2.to_degrees(),
                    );
                }
            }
            Err(error) => eprintln!(
                "partial-revolution display declined faces={} error={error}",
                proposals.len()
            ),
        }
    }
    selected
}

fn spline_frame(surface: &NurbsSurface) -> Option<RevolutionFrame> {
    // Limit this path to the one-span quadratic spline profile and one-span
    // sweep. The usual circle and line profiles belong to the earlier lanes.
    if surface.degree_u != 2 || surface.degree_v != 2
        || surface.knots_v.len() != 6 || surface.control_points.len() != 3
        || surface.control_points.iter().any(|row| row.len() != 3)
    {
        return None;
    }
    let turn = revolution_structure(surface)?;
    if turn.sweep <= angular_cap_radians() || turn.sweep > std::f64::consts::FRAC_PI_2 {
        return None;
    }
    let profile = &turn.generatrix;
    let [lo, hi] = profile.domain().ok()?;
    if profile.knots[..3] != [lo; 3] || profile.knots[3..] != [hi; 3] {
        return None;
    }
    let frame = &turn.frame;
    let rebuilt = brep_geometry::make_revolution(frame.origin, frame.axis, profile, turn.sweep).ok()?;
    let mut scale: f64 = 0.0;
    let mut world: f64 = 0.0;
    for control in surface.control_points.iter().flatten() {
        if !(control.w > 0.0 && control.w.is_finite()) {
            return None;
        }
        let p = control.point().ok()?;
        scale = scale.max(p.sub(frame.origin).length());
        world = world.max(p.length());
    }
    let band = 2e-12 * scale + 64.0 * f64::EPSILON * world;
    if surface.knots_u != rebuilt.knots_u || surface.knots_v != rebuilt.knots_v {
        return None;
    }
    let w0 = surface.control_points[0][0].w;
    let rebuilt_w0 = rebuilt.control_points[0][0].w;
    for (stored, expected) in surface.control_points.iter().flatten().zip(rebuilt.control_points.iter().flatten()) {
        if stored.point().ok()?.sub(expected.point().ok()?).length() > band
            || (stored.w / w0 - expected.w / rebuilt_w0).abs() > 2e-12
        {
            return None;
        }
    }
    let meridian = |control: &brep_geometry::Vec4| {
        let p = control.point().ok()?.sub(frame.origin);
        let radius = p.dot(frame.x_axis);
        (radius > band && p.dot(frame.y_axis).abs() <= band)
            .then_some(Vec2 { x: radius, y: p.dot(frame.axis) })
    };
    let [a, b, c] = [
        meridian(&profile.control_points[0])?,
        meridian(&profile.control_points[1])?,
        meridian(&profile.control_points[2])?,
    ];
    let d = Vec2 { x: c.x - a.x, y: c.y - a.y };
    if ((b.x - a.x) * d.y - (b.y - a.y) * d.x).abs() <= band * d.x.hypot(d.y) {
        return None;
    }
    // Positive weights and a strictly advancing scalar projection of the
    // three controls prove that the profile cannot double back on itself.
    if ![[1.0, 0.0], [0.0, 1.0], [d.x, d.y]].into_iter().any(|[x, y]| {
        let first = (b.x - a.x) * x + (b.y - a.y) * y;
        let second = (c.x - b.x) * x + (c.y - b.y) * y;
        first * second >= 0.0 && (first + second).abs() > band * x.hypot(y)
    }) || brep_geometry::recognize_circle(profile, lo, hi, band).is_some() {
        return None;
    }
    Some(turn.frame)
}

fn sector_directions(
    carrier: &PartialConeTorus,
    face: &FaceRecord,
) -> [Option<CircularDirection>; 2] {
    let (angular, meridian) = match carrier.kind {
        PartialConeTorusKind::Cone {
            radius0, radius1, ..
        } => (radius0.max(radius1), None),
        PartialConeTorusKind::Torus {
            major,
            minor,
            meridian_sweep,
            ..
        } => (major + minor, Some((minor, meridian_sweep.abs()))),
    };
    let angular_axis = usize::from(!carrier.angular_is_u);
    let meridian_axis = 1 - angular_axis;
    let knots = [&face.surface.knots_u, &face.surface.knots_v];
    let direction = |index: usize, radius, sweep| CircularDirection {
        sweep,
        radius,
        spans: (knots[index].len() - 4) / 2,
    };
    let mut out = [None; 2];
    out[angular_axis] = Some(direction(angular_axis, angular, carrier.sweep));
    out[meridian_axis] = meridian.map(|(radius, sweep)| direction(meridian_axis, radius, sweep));
    out
}

fn sector_edge_radius(
    carrier: &PartialConeTorus,
    face: &FaceRecord,
    coedge: &CoedgeRecord,
) -> Option<f64> {
    let meridian_radius = match carrier.kind {
        PartialConeTorusKind::Torus { minor, .. } => Some(minor),
        PartialConeTorusKind::Cone { .. } => None,
    };
    circular_trim_radius(
        &carrier.frame, usize::from(!carrier.angular_is_u), meridian_radius, face, coedge,
    )
}

fn circular_trim_radius(
    frame: &RevolutionFrame,
    angular: usize,
    meridian_radius: Option<f64>,
    face: &FaceRecord,
    coedge: &CoedgeRecord,
) -> Option<f64> {
    let mut min = [f64::INFINITY; 2];
    let mut max = [f64::NEG_INFINITY; 2];
    for control in &coedge.pcurve.control_points {
        let uv = control.point().ok()?;
        for (i, value) in [uv.x, uv.y].into_iter().enumerate() {
            min[i] = min[i].min(value);
            max[i] = max[i].max(value);
        }
    }
    let extent = [max[0] - min[0], max[1] - min[1]];
    let meridian = 1 - angular;
    if extent[angular] > 0.0 && extent[meridian] <= 1e-12 * extent[angular] {
        let [u, v] = [0, 1].map(|i| min[i] + extent[i] * 0.5);
        let point = face.surface.evaluate(u, v).ok()?;
        let offset = point.sub(frame.origin);
        let axis = frame.axis;
        let radius = offset.sub(axis.scale(offset.dot(axis))).length();
        (radius > 0.0 && radius.is_finite()).then_some(radius)
    } else if extent[meridian] > 0.0 && extent[angular] <= 1e-12 * extent[meridian] {
        meridian_radius
    } else {
        None
    }
}

fn face_angles(mesh: &Mesh, face_id: u32, carrier: &Carrier) -> (usize, f64, f64) {
    let frame = carrier.frame();
    let meridian = carrier.torus_major_radius();
    let angle = |index: u32| {
        let offset = index as usize * 3;
        let p = &mesh.positions[offset..offset + 3];
        let delta = Vec3::new(p[0], p[1], p[2]).sub(frame.origin);
        let x = delta.dot(frame.x_axis);
        let y = delta.dot(frame.y_axis);
        let radius = x.hypot(y);
        let azimuth = (radius > 1e-8 * carrier.radius()).then(|| y.atan2(x));
        let profile = meridian.map(|major| delta.dot(frame.axis).atan2(radius - major));
        [azimuth, profile]
    };
    let mut count = 0;
    let mut max_turn = [0.0_f64; 2];
    for (id, indices) in mesh.face_ids.iter().zip(mesh.indices.chunks_exact(3)) {
        if *id != face_id {
            continue;
        }
        count += 1;
        let [a, b, c] = [angle(indices[0]), angle(indices[1]), angle(indices[2])];
        for (from, to) in [(a, b), (b, c), (c, a)] {
            for axis in 0..2 {
                if let (Some(from), Some(to)) = (from[axis], to[axis]) {
                    let delta = from - to;
                    max_turn[axis] = max_turn[axis].max(delta.sin().atan2(delta.cos()).abs());
                }
            }
        }
    }
    (count, max_turn[0], max_turn[1])
}
