//! A pinned endpoint can prevent projection onto a carrier. If the edge
//! already lies on its planar mate, pulling its interior off that plane can
//! just move a gap from one face to the other, again on every STEP reread.
//! Compare complete shells so neither a local projection nor a failed
//! alternative can override a better original import.

use super::*;

type Built = (
    BrepSolid,
    Option<readings::TrimCapture>,
    readings::BodyReadings,
);

#[derive(Default)]
pub(super) enum Review {
    #[default]
    Off,
    Screen(HashSet<u64>),
    Triggered,
    Alternative {
        retained: HashSet<u64>,
        resolution: f64,
    },
}

pub(super) fn select(
    mut read: impl FnMut(&mut Review) -> Result<Built, StepBodyError>,
) -> Result<Built, StepBodyError> {
    let mut review = if crate::switch!("BREP_STEP_TWO_FACE_RECONCILE", true)
        && crate::step_import::clamped_boundary_mode() == crate::env_read::Mode::On
    {
        Review::Screen(HashSet::default())
    } else {
        Review::Off
    };
    let original = read(&mut review)?;
    if matches!(review, Review::Triggered) {
        // A failed second reconstruction must not cost a successful import.
        let candidate = super::super::args::boundary(std::panic::AssertUnwindSafe(|| {
            let mut alternative = Review::Alternative {
                retained: HashSet::default(),
                resolution: 0.,
            };
            let result = read(&mut alternative)?;
            Ok::<_, StepBodyError>(
                (alternative.accepts(&original.0, &result.0) == Some(true)).then_some(result),
            )
        }))
        .ok()
        .flatten();
        if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
            eprintln!("STEP_TWO_FACE_RECONCILE selected={}", candidate.is_some());
        }
        if let Some(result) = candidate {
            return Ok(result);
        }
    }
    Ok(original)
}

impl Review {
    pub(super) fn begin(&mut self, open: bool, vertices: &[VertexRecord]) {
        if open {
            *self = Self::Off;
        }
        if let Self::Alternative { resolution, .. } = self {
            // A lower bound on the bounded source diagonal, before any
            // carrier extension. No extra allowance from file precision.
            let mut lo = Vec3::new(f64::INFINITY, f64::INFINITY, f64::INFINITY);
            let mut hi = lo.scale(-1.);
            for v in vertices {
                let p = v.point;
                lo = Vec3::new(lo.x.min(p.x), lo.y.min(p.y), lo.z.min(p.z));
                hi = Vec3::new(hi.x.max(p.x), hi.y.max(p.y), hi.z.max(p.z));
            }
            *resolution = 1e-7 * hi.sub(lo).length();
        }
    }

    pub(super) fn retained(&self, edge: u64) -> bool {
        matches!(self, Self::Alternative {retained,..} if retained.contains(&edge))
    }

    /// Called only for a fitted approximation. An exact shared iso row
    /// remains authoritative on both reads.
    pub(super) fn keep_source(
        &mut self,
        faces: &[PendingFace],
        face: &PendingFace,
        edge: &EdgeRecord,
        fit: &NurbsCurve,
        band: f64,
    ) -> Result<bool, String> {
        match self {
            Self::Screen(seen) => {
                if seen.insert(edge.id) && triggers(faces, face, edge, fit, band) == Some(true) {
                    *self = Self::Triggered;
                }
            }
            Self::Alternative { retained, .. } => {
                if retained.contains(&edge.id) {
                    return Ok(true);
                }
                let Some(improvement) = safe_fit(faces, face, edge, fit, band) else {
                    return Err("step_import: cannot compare the two incident carriers".into());
                };
                if !improvement {
                    retained.insert(edge.id);
                    return Ok(true);
                }
            }
            _ => {}
        }
        Ok(false)
    }

    fn accepts(&self, baseline: &BrepSolid, trial: &BrepSolid) -> Option<bool> {
        let Self::Alternative {
            retained,
            resolution,
        } = self
        else {
            return None;
        };
        if retained.is_empty()
            || !resolution.is_finite()
            || baseline.vertices.len() != trial.vertices.len()
            || baseline.edges.len() != trial.edges.len()
            || closure(trial)? > closure(baseline)?
        {
            return None;
        }
        let mut counts = HashMap::<u64, usize>::default();
        let (mut before, mut after) = (0.0f64, 0.0f64);
        let old_faces = &baseline.shells.first()?.faces;
        let faces = &trial.shells.first()?.faces;
        if old_faces.len() != faces.len() {
            return None;
        }
        for (previous, f) in old_faces.iter().zip(faces) {
            if previous.id != f.id
                || !previous
                    .loops
                    .iter()
                    .flat_map(|l| &l.coedges)
                    .map(|co| co.edge_id)
                    .eq(f.loops.iter().flat_map(|l| &l.coedges).map(|co| co.edge_id))
            {
                return None;
            }
            for co in f.loops.iter().flat_map(|l| &l.coedges) {
                let edge = trial.edges.iter().find(|e| e.id == co.edge_id)?;
                let old = baseline.edges.iter().find(|e| e.id == co.edge_id)?;
                if edge.t0 != old.t0 || edge.t1 != old.t1 || edge.degenerate != old.degenerate {
                    return None;
                }
                if !edge.degenerate {
                    let ts = stations(old, &edge.curve);
                    let (a, b) = standoffs(&previous.surface, &f.surface, old, &edge.curve, &ts)?;
                    before = before.max(a);
                    after = after.max(b);
                }
                if retained.contains(&edge.id) {
                    let bar = crate::KernelTolerances::for_scale(
                        surface_scale(&f.surface).ok()?,
                        IMPORT_IDENTITY_TOLERANCE,
                    )
                    .pcurve_consistency;
                    if !tracks_foot(&f.surface, edge, &co.pcurve, co.forward, bar) {
                        return None;
                    }
                    *counts.entry(edge.id).or_insert(0usize) += 1;
                }
            }
        }
        Some(retained.iter().all(|id| counts.get(id) == Some(&2)) && after <= before + resolution)
    }
}

pub(super) fn tracks_foot(
    surface: &NurbsSurface,
    edge: &EdgeRecord,
    trim: &NurbsCurve,
    forward: bool,
    band: f64,
) -> bool {
    super::loops::image_to_foot(surface, trim, &edge.curve, edge.t0, edge.t1, forward)
        .is_ok_and(|(distance, _)| distance <= band)
}

fn mate<'a>(faces: &'a [PendingFace], face: &PendingFace, id: u64) -> Option<&'a NurbsSurface> {
    let mut it = faces.iter().filter(|f| {
        f.face_ref != face.face_ref && f.bounds.iter().any(|(l, _)| l.iter().any(|p| p.0 == id))
    });
    let s = &it.next()?.surface;
    it.next().is_none().then_some(s)
}

fn triggers(
    faces: &[PendingFace],
    face: &PendingFace,
    edge: &EdgeRecord,
    fit: &NurbsCurve,
    band: f64,
) -> Option<bool> {
    let target = &face.surface;
    let first = distance(target, edge.curve.evaluate(edge.t0).ok()?)?;
    let last = distance(target, edge.curve.evaluate(edge.t1).ok()?)?;
    if first.max(last) <= band {
        return Some(false);
    }
    let plane = mate(faces, face, edge.id)?;
    // With positive weights the control hull lies in the same planar band.
    if !plane.is_affine().ok()?
        || !edge.curve.control_points.iter().all(|p| {
            p.w > 0.
                && p.point()
                    .ok()
                    .and_then(|q| distance(plane, q))
                    .is_some_and(|d| d <= IMPORT_IDENTITY_TOLERANCE)
        })
    {
        return Some(false);
    }
    if !needs_projection(plane, edge, fit, band)? && !needs_projection(target, edge, fit, band)? {
        return Some(false);
    }
    let (before, after) = standoffs(target, target, edge, fit, &stations(edge, fit))?;
    Some(after >= before)
}

fn safe_fit(
    faces: &[PendingFace],
    face: &PendingFace,
    edge: &EdgeRecord,
    fit: &NurbsCurve,
    band: f64,
) -> Option<bool> {
    let ts = stations(edge, fit);
    for s in [&face.surface, mate(faces, face, edge.id)?] {
        let (before, after) = standoffs(s, s, edge, fit, &ts)?;
        if after > before + IMPORT_IDENTITY_TOLERANCE || needs_projection(s, edge, fit, band)? {
            return Some(false);
        }
    }
    Some(true)
}

// A selection needs two complete measurements. Allow more work only here,
// preserving both the integrator's precision and the shell closure cap.
fn closure(s: &BrepSolid) -> Option<f64> {
    use brep_topology::soundness::{shell_vector_areas_with_budget, VECTOR_AREA_SPAN_BUDGET};
    let r = shell_vector_areas_with_budget(s, 2 * VECTOR_AREA_SPAN_BUDGET);
    let [a] = r.shells.as_slice() else {
        return None;
    };
    if !r.unreadable.is_empty()
        || !a.closed
        || matches!(a.reading(), crate::ClosureReading::Unmeasured { .. })
    {
        return None;
    }
    let norm = a.trim_residual.length();
    (norm <= super::closure::closure_cap(s, a)).then_some(norm)
}
fn distance(s: &NurbsSurface, p: Vec3) -> Option<f64> {
    let d = crate::project_point_to_surface(s, p).ok()?.distance;
    d.is_finite().then_some(d)
}

// Sample both knot partitions including short spans missed by a uniform grid.
fn stations(e: &EdgeRecord, c: &NurbsCurve) -> Vec<f64> {
    let mut stations = vec![e.t0, e.t1];
    for crv in [&e.curve, c] {
        for k in crv.knots.windows(2) {
            let a = k[0].max(e.t0);
            let b = k[1].min(e.t1);
            if a < b {
                for i in 0..8 {
                    stations.push(a + (b - a) * (i as f64 / 8.));
                }
            }
        }
    }
    stations.sort_by(f64::total_cmp);
    stations.dedup();
    stations
}

// Give each curve both projection seeds, so a stalled Newton walk on
// only one of them cannot decide the comparison. At shell level use each
// face's own carrier, including any extension made during that read.
fn standoffs(
    original: &NurbsSurface,
    s: &NurbsSurface,
    e: &EdgeRecord,
    c: &NurbsCurve,
    t: &[f64],
) -> Option<(f64, f64)> {
    let (mut before, mut after) = (0.0f64, 0.0f64);
    for &x in t {
        let a = e.curve.evaluate(x).ok()?;
        let b = c.evaluate(x).ok()?;
        let u = crate::project_point_to_surface(original, a).ok()?;
        let v = crate::project_point_to_surface(s, b).ok()?;
        let old = crate::project_point_to_surface_seeded(original, a, v.u, v.v)
            .map_or(u.distance, |p| p.distance.min(u.distance));
        let new = crate::project_point_to_surface_seeded(s, b, u.u, u.v)
            .map_or(v.distance, |p| p.distance.min(v.distance));
        if !(old.is_finite() && new.is_finite()) {
            return None;
        }
        before = before.max(old);
        after = after.max(new);
    }
    Some((before, after))
}

// Match the five interior probes of reconcile_edges_onto_surfaces.
fn needs_projection(s: &NurbsSurface, e: &EdgeRecord, c: &NurbsCurve, band: f64) -> Option<bool> {
    for k in 0..5 {
        let t = e.t0 + (e.t1 - e.t0) * (0.1 + 0.2 * k as f64);
        if distance(s, c.evaluate(t).ok()?)? > band {
            return Some(true);
        }
    }
    Some(false)
}

