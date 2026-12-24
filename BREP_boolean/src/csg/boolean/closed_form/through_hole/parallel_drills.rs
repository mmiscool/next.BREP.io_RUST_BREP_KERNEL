//! One n-ary subtraction by mutually disjoint, through-going cylinders.
//! Check each tool against the *uncut* solid. Pair clearance then proves
//! that no other hole can change its two crossings.
use super::super::{mode, plain, renumber, BooleanOptions, Mode};
use super::{
    append_walls, crossings, recognise, AnalyticSurface, BrepSolid, KernelTolerances, Vec3,
};
use std::f64::consts::PI;

struct Disk {
    centre: Vec3,
    radius: f64,
}

fn clear(disks: &mut [Disk], margin: f64) -> bool {
    // Sweep the projected intervals. Only overlapping intervals (including
    // the clearance) need the exact disk distance.
    // Centres are projected relative to the first base in world axes.
    // Any coordinate works here since |dx| never exceeds the distance.
    let left = |d: &Disk| d.centre.x - d.radius;
    disks.sort_unstable_by(|a, b| left(a).total_cmp(&left(b)));
    for (i, a) in disks.iter().enumerate() {
        for b in &disks[i + 1..] {
            if left(b) > a.centre.x + a.radius + margin {
                break;
            }
            if !(a.centre.sub(b.centre).length() > a.radius + b.radius + margin) {
                return false;
            }
        }
    }
    true
}

pub(crate) fn try_subtract(operands: &[BrepSolid], options: &BooleanOptions) -> Option<BrepSolid> {
    if !matches!(mode(), Mode::On) || !plain(options) {
        return None;
    }
    let (plate, tools) = operands.split_first()?;
    let [shell] = plate.shells.as_slice() else {
        return None;
    };
    if tools.len() < 2
        || plate.genus != 0
        || shell.faces.is_empty()
        || shell
            .faces
            .iter()
            .any(|f| f.loops.len() != 1 || !f.surface.is_affine().unwrap_or(false))
    {
        return None;
    }
    let first = recognise(&tools[0]).ok()?;
    let r = crate::imprint::loopback::working_resolution().or_else(|| {
        brep_topology::Resolution::of(&operands.iter().collect::<Vec<_>>()).map(|m| m.r)
    })?;
    if !(r.is_finite() && r > 0.0) {
        return None;
    }

    let mut policy = KernelTolerances::for_solid(plate, options.tolerance);
    let mut magnitude = 0.0_f64;
    for operand in operands {
        let candidate = KernelTolerances::for_solid(operand, options.tolerance);
        if candidate.sew_search > policy.sew_search {
            policy = candidate;
        }
        for v in &operand.vertices {
            magnitude = magnitude.max(v.point.length());
        }
    }
    policy.check().ok()?;
    let margin = r + 128.0 * f64::EPSILON * magnitude;
    // A drill that ends on the face it leaves by, within the resolution,
    // removes what one running on past it does.
    let flush = crate::switch!("BREP_PARALLEL_DRILLS_FLUSH", true).then_some(r);
    let mut disks = Vec::with_capacity(tools.len());
    let mut plans = Vec::with_capacity(tools.len());
    let mut caps = None;
    let source = crate::solid_mass_properties(plate).ok()?;
    let mut volume = source.volume;
    let mut area = source.surface_area;
    // Rules A and C. The gap must clear r along the full wall as well as
    // at both rims. A dot close to one does not certify perpendicularity.
    const SINE: f64 = 128.0 * f64::EPSILON;
    for tool in tools {
        let drill = recognise(tool).ok()?;
        let sine = first.axis.cross(drill.axis).length();
        if !(sine <= SINE && drill.radius > margin) {
            return None;
        }
        let found = crossings(plate, &drill, margin, flush, &policy).ok()?;
        let [lo, hi] = found.as_slice() else {
            return None;
        };
        let pair = (lo.face.min(hi.face), lo.face.max(hi.face));
        if caps.replace(pair).is_some_and(|previous| previous != pair) {
            return None;
        }
        for face in [lo.face, hi.face] {
            let AnalyticSurface::Plane { u_dir, v_dir, .. } =
                shell.faces[face].surface.analytic()?
            else {
                return None;
            };
            let n = u_dir.cross(*v_dir).normalized().ok()?;
            if !(n.cross(drill.axis).length() <= SINE) {
                return None;
            }
        }
        // Project the whole tool onto the plane normal to the first
        // axis. Even roundoff-sized tilt contributes its full drift.
        disks.push(Disk {
            centre: first.radial(drill.base),
            radius: drill.radius + drill.height * sine,
        });
        let depth = hi.level - lo.level;
        volume -= PI * drill.radius * drill.radius * depth;
        area += 2.0 * PI * drill.radius * (depth - drill.radius);
        plans.push((drill, found));
    }
    if !clear(&mut disks, margin) || !(volume > 0.0 && area > 0.0) {
        return None;
    }
    let mut result = plate.clone();
    let vertex = plate.vertices.iter().map(|v| v.id).max()?.checked_add(1)?;
    let edge = plate.edges.iter().map(|e| e.id).max()?.checked_add(1)?;
    vertex.checked_add(2 * tools.len() as u64)?;
    edge.checked_add(3 * tools.len() as u64)?;
    let mut ids = (vertex, edge);
    for (drill, found) in plans {
        append_walls(&mut result, &drill, &found, &mut ids).ok()?;
    }
    renumber(&mut result);
    result.mass_properties_cache = Default::default();
    super::super::super::refresh_derived_genus(&mut result);
    if result.genus as usize != tools.len() || !result.validate_detailed(&policy).issues.is_empty()
    {
        return None;
    }
    let mass = crate::solid_mass_properties(&result).ok()?;
    if !((mass.volume - volume).abs() <= volume * 1e-9
        && (mass.surface_area - area).abs() <= area * 1e-9)
    {
        return None;
    }
    if crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("parallel drills tools={} r={r:e}", tools.len());
    }
    Some(result)
}

