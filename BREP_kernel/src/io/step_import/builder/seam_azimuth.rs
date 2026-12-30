//! On which line a cylinder given by its two rims alone gets its seam.
//!
//! `stitch_seam_circle_loops` adds the seam where the file's axis placement
//! begins to count its angle. A window may stand there: the added seam then
//! runs through open air, and what is measured against the wall's boundary
//! finds an edge where there is none (ABC 00000646 #234, 00001138 #714,
//! 00000290 #38).
//!
//! Such a wall is turned about its axis, before any pass puts its zero angle
//! into the edges it shares: to the middle of the widest range that windows
//! leave free and where each rim is met once, the first from the file's own
//! zero among equals. The seam is proven where it is made, against every edge
//! of the wall as kept. Where it is not, or the body is refused, the body is
//! built again with that wall as the file has it, and the import says so.
//!
//! Only cylinders are turned. Of any wall whose added seam, as it is made, is not
//! proven clear of a window, the import says so.
//!
//! A wall whose windows are proven clear of the line stays to the bit; a rim
//! that alone is wavy there is `clear_seam`'s.
use super::readings::SeamKept;
use super::*;
use brep_geometry::analytic_surface::RevolutionFrame;
use brep_geometry::free_azimuth::{holds, is_free, widest_free_middle, Chain};

type Built = (BrepSolid, Option<readings::TrimCapture>, readings::BodyReadings);

/// What the builds of one body tell each other.
#[derive(Default)]
pub(super) struct Azimuths {
    on: bool,
    /// No wall is turned, or not these.
    stay_all: bool,
    stay: HashSet<usize>,
    /// In the build just done: was any turned, and whose seam was not proven.
    turned: bool,
    unproven: HashSet<usize>,
}

impl Azimuths {
    pub(super) fn built(&mut self, walls: &Walls) {
        self.unproven.extend(&walls.unproven);
    }
}

/// What one build keeps of it. All empty with the switch off.
#[derive(Default)]
pub(super) struct Walls {
    on: bool,
    /// `ADVANCED_FACE` refs of the walls turned whose seam is not yet proven.
    unproven: HashSet<usize>,
    /// Those whose windows and rims leave no line free.
    no_line: HashSet<usize>,
    /// The rims of the walls turned: their curves are kept as they are, and cut at the seam.
    rims: HashSet<u64>,
}

impl Walls {
    /// Is this the rim of a turned wall?
    pub(super) fn keeps(&self, edge: u64) -> bool {
        self.rims.contains(&edge)
    }
}

pub(super) fn settle(mut read: impl FnMut(&mut Azimuths) -> Result<Built, StepBodyError>) -> Result<Built, StepBodyError> {
    let mut azimuths = Azimuths { on: crate::switch!("BREP_STEP_CLEAR_SEAM_AZIMUTH", false), ..Default::default() };
    if !azimuths.on {
        return read(&mut azimuths);
    }
    loop {
        azimuths.turned = false;
        azimuths.unproven.clear();
        // A turned wall that breaks the reading must not cost the import.
        let built = super::super::args::boundary(std::panic::AssertUnwindSafe(|| read(&mut azimuths)));
        if !azimuths.turned || (built.is_ok() && azimuths.unproven.is_empty()) {
            return built;
        }
        // Once the walls that failed; then all, which ends it.
        azimuths.stay_all = built.is_err() || !azimuths.stay.is_empty();
        azimuths.stay = std::mem::take(&mut azimuths.unproven);
    }
}

enum Line {
    /// The file's own is clear of the windows, or the wall is none of ours, or cannot be read.
    AsItIs,
    NoOther,
    Turned(NurbsSurface),
}

impl SolidBuilder<'_> {
    pub(super) fn turn_walls_with_a_window_on_the_seam(&mut self, faces: &mut [PendingFace], azimuths: &mut Azimuths) {
        if !azimuths.on {
            return;
        }
        self.walls.on = true;
        for face in faces {
            if azimuths.stay_all || azimuths.stay.contains(&face.face_ref) {
                continue;
            }
            // What cannot be read here is told where the seam is made (`judge_seam`).
            match self.line_for(face).unwrap_or(Line::AsItIs) {
                Line::AsItIs => {}
                Line::NoOther => {
                    self.walls.no_line.insert(face.face_ref);
                }
                Line::Turned(surface) => {
                    face.surface = surface;
                    self.walls.unproven.insert(face.face_ref);
                    self.walls.rims.extend(face.bounds.iter().filter(|(specs, _)| specs.len() == 1).map(|(specs, _)| specs[0].0));
                    azimuths.turned = true;
                }
            }
        }
    }

    fn line_for(&self, face: &PendingFace) -> Result<Line, String> {
        let ids: Vec<u64> = face.bounds.iter().flat_map(|(specs, _)| specs.iter().map(|spec| spec.0)).collect();
        // Two rims and a window, and no seam of the file's own.
        if face.bounds.len() < 3
            || ids.iter().any(|&id| self.edge_record(id).degenerate)
            || ids.iter().collect::<HashSet<_>>().len() != ids.len()
        {
            return Ok(Line::AsItIs);
        }
        // The file declares the cylinder and its axis; the kernel's reading of it tells where the
        // chart in use begins, and how long it is.
        let entity = self.resolver.get(face.surface_ref)?;
        let Some(args) = entity.find("CYLINDRICAL_SURFACE") else { return Ok(Line::AsItIs) };
        let placed = self.resolver.placement(arg(args, 1, "CYLINDRICAL_SURFACE")?.as_ref_id()?)?;
        let Some(crate::AnalyticSurface::RuledRevolution { frame: chart, rho0, height, .. }) = face.surface.analytic() else {
            return Ok(Line::AsItIs);
        };
        // All is seen from the axis as declared. The chart's own is found from the circle at one of
        // its ends, and stands off the farther the longer and thinner the wall.
        if placed.z.dot(chart.axis) <= 0.0 {
            return Ok(Line::AsItIs);
        }
        let x_axis = chart.x_axis.sub(placed.z.scale(chart.x_axis.dot(placed.z))).normalized()?;
        let frame = &RevolutionFrame { origin: placed.origin, axis: placed.z, x_axis, y_axis: placed.z.cross(x_axis) };
        let clearance = seam_clearance(&face.surface)?;
        let mut chains = Vec::with_capacity(face.bounds.len());
        for (specs, _) in &face.bounds {
            let Some(chain) = self.chain(specs, 0.25 * clearance)? else { return Ok(Line::AsItIs) };
            let Some(turns) = chain.turns(frame) else { return Ok(Line::AsItIs) };
            chains.push((chain, turns));
        }
        if chains.iter().filter(|(_, turns)| turns.abs() == 1).count() != 2 || chains.iter().any(|(_, turns)| turns.abs() > 1) {
            return Ok(Line::AsItIs);
        }
        let (mut taken, mut back, mut within) = (Vec::new(), Vec::new(), f64::INFINITY);
        let mut nearest_rim = f64::INFINITY;
        for (chain, turns) in &chains {
            if *turns == 0 {
                let Some((ranges, nearest)) = chain.covered(frame) else { return Ok(Line::AsItIs) };
                taken.extend(ranges);
                within = within.min(nearest);
            } else {
                let Some((ranges, nearest)) = chain.turned_back(frame, f64::from(*turns)) else { return Ok(Line::AsItIs) };
                back.extend(ranges);
                nearest_rim = nearest_rim.min(nearest);
            }
        }
        // So far out and so thin that rounding could rank two gaps: not read.
        // Counted from the whole curves of the edges, which every control read here is blended from.
        let mut largest = coordinate(frame.origin);
        for &id in &ids {
            for control in &self.edge_record(id).curve.control_points {
                if !(control.w > 0.0) {
                    return Ok(Line::AsItIs);
                }
                largest = largest.max(coordinate(control.point()?));
            }
        }
        let degree = chains.iter().map(|(chain, _)| chain.degree()).max().unwrap_or(0);
        if !holds(largest, within.min(nearest_rim), degree) {
            return Ok(Line::AsItIs);
        }
        // Seen from the axis, what the proof of the seam will ask for, and a little over.
        let margin = (1.01 * clearance / within).min(1.0).asin();
        // Today's seam stands where the chart in use begins, which need not be the file's reference:
        // `relocate_periodic_rim_seams` and `split_seam_crossing_edges` bring the rims' corners
        // there, or leave them where they are within a ten-thousandth of a turn.
        if is_free(&taken, 0.0, margin + 1e-4 * TAU) {
            return Ok(Line::AsItIs);
        }
        taken.extend(back);
        let Some(azimuth) = widest_free_middle(&taken, margin, frame, placed.x) else {
            return Ok(Line::NoOther);
        };
        let (sin, cos) = azimuth.sin_cos();
        let base = frame.origin.add(frame.axis.scale(chart.origin.sub(frame.origin).dot(frame.axis)));
        let turned = Frame {
            origin: base,
            x: frame.x_axis.scale(cos).add(frame.y_axis.scale(sin)),
            y: frame.y_axis.scale(cos).sub(frame.x_axis.scale(sin)),
            z: frame.axis,
        };
        let surface = build_cylinder(&turned, *rho0, base, *height)?;
        Ok(if same_cylinder(&face.surface, &surface, frame)? { Line::Turned(surface) } else { Line::AsItIs })
    }

    /// One bound as it is run through; `None` where it cannot be read or does not close.
    fn chain(&self, specs: &[(u64, bool)], most: f64) -> Result<Option<Chain>, String> {
        let mut curves = Vec::with_capacity(specs.len());
        for &(id, forward) in specs {
            let edge = self.edge_record(id);
            let Some(curve) = clear_seam::piece_between(&edge.curve, edge.t0, edge.t1) else { return Ok(None) };
            curves.push(if forward { curve } else { curve.reversed()? });
        }
        Ok(Chain::new(&curves, one_point(), most))
    }

    /// Is this closed edge the circle of `surface` at the height of `vertex`, but for what two
    /// points may differ and be one? For the rims of turned walls, whose curves are kept else.
    pub(super) fn is_circle_of(&self, surface: &NurbsSurface, edge: u64, vertex: Vec3) -> bool {
        let Some(crate::AnalyticSurface::RuledRevolution { rho0, rho1, .. }) = surface.analytic() else { return false };
        let Some((frame, height)) = axis_through_both_ends(surface) else { return false };
        let up = vertex.sub(frame.origin).dot(frame.axis);
        let radius = rho0 + (rho1 - rho0) * up / height;
        self.chain(&[(edge, true)], one_point()).ok().flatten().is_some_and(|chain| chain.is_ring(&frame, radius, up, one_point()))
    }

    /// Judges the seam just made for a wall: of a turned one, clear of each of its edges; of any
    /// other, clear of its windows, or the import says so.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn judge_seam(
        &mut self,
        surface: &NurbsSurface,
        face_ref: usize,
        surface_ref: usize,
        bounds: &[(Vec<(u64, bool)>, bool)],
        joined: [usize; 2],
        ends: [u64; 2],
        seam: &NurbsCurve,
    ) {
        if !self.walls.on {
            return;
        }
        let turned = self.walls.unproven.contains(&face_ref);
        let edges: Vec<u64> = bounds
            .iter()
            .enumerate()
            .filter(|(index, _)| turned || !joined.contains(index))
            .flat_map(|(_, (specs, _))| specs.iter().map(|spec| spec.0))
            .collect();
        let clear = seam_clearance(surface).is_ok_and(|clearance| self.clear_but_at(seam, &edges, ends, clearance, one_point()));
        match (turned, clear) {
            (true, true) => {
                self.walls.unproven.remove(&face_ref);
            }
            // The body is built again.
            (true, false) | (false, true) => {}
            (false, false) => {
                let cylinder = self.resolver.get(surface_ref).is_ok_and(|entity| entity.has("CYLINDRICAL_SURFACE"));
                self.crossed_seams.push(if self.walls.no_line.contains(&face_ref) {
                    SeamKept::NoFreeLine(face_ref)
                } else if cylinder {
                    SeamKept::Unproven(face_ref)
                } else {
                    SeamKept::NotTurned(face_ref)
                });
            }
        }
    }
}

/// The axis of a ruled surface of revolution from the middle of its first circle to that of its
/// last, and how long it is: between them it is off by rounding alone, however thin the wall.
fn axis_through_both_ends(surface: &NurbsSurface) -> Option<(RevolutionFrame, f64)> {
    // Full circles of nine control points, as every surface read as one has.
    let rows = &surface.control_points;
    let last = rows.first()?.len().checked_sub(1)?;
    let end = |column: usize| -> Option<[Vec3; 2]> {
        let [near, far] = [rows.first()?.get(column)?.point().ok()?, rows.get(4)?.get(column)?.point().ok()?];
        Some([near.add(far).scale(0.5), near])
    };
    let ([origin, near], [top, _]) = (end(0)?, end(last)?);
    let along = top.sub(origin);
    let axis = along.normalized().ok()?;
    let out = near.sub(origin);
    let x_axis = out.sub(axis.scale(out.dot(axis))).normalized().ok()?;
    Some((RevolutionFrame { origin, axis, x_axis, y_axis: axis.cross(x_axis) }, along.length()))
}

/// The largest, but for its sign.
fn coordinate(p: Vec3) -> f64 {
    p.x.abs().max(p.y.abs()).max(p.z.abs())
}

/// The most two points differ and are one.
fn one_point() -> f64 {
    crate::KernelTolerances::for_scale(1.0, 1e-7).model
}

/// Edges farther apart than this have trims that do not meet (`clear_seam`).
fn seam_clearance(surface: &NurbsSurface) -> Result<f64, String> {
    Ok(2.0 * crate::KernelTolerances::for_scale(surface_scale(surface)?, 1e-7).pcurve_consistency)
}

/// Do two charts begin and end at the same heights and radii about the axis of `frame`, but for rounding?
fn same_cylinder(one: &NurbsSurface, other: &NurbsSurface, frame: &RevolutionFrame) -> Result<bool, String> {
    let rounding = 256.0 * f64::EPSILON * (frame.origin.length() + surface_scale(one)?);
    let rings = |surface: &NurbsSurface| -> Result<[[f64; 2]; 2], String> {
        let ([u, _], [v0, v1]) = (surface.domain_u()?, surface.domain_v()?);
        let at = |v: f64| -> Result<[f64; 2], String> {
            let d = surface.evaluate(u, v)?.sub(frame.origin);
            let up = d.dot(frame.axis);
            Ok([up, d.sub(frame.axis.scale(up)).length()])
        };
        Ok([at(v0)?, at(v1)?])
    };
    let (one, other) = (rings(one)?, rings(other)?);
    Ok(one.iter().flatten().zip(other.iter().flatten()).all(|(p, q)| (p - q).abs() <= rounding))
}
