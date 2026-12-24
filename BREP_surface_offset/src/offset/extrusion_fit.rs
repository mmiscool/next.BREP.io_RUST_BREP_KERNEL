//! A translation adds no curvature along its rulings. Using their length
//! to stop fitting the transverse profile can leave even a small trim far
//! from its pointwise offset. Keep the original domain so opposite sheets
//! can still share a basis, and refine only the profile spans whose basis
//! functions also act on the trim.

use super::*;

pub(super) fn refine(
    face: &FaceRecord,
    fit: &NurbsSurface,
    evaluator: &OffsetEvaluator,
    distance: f64,
    contract: f64,
    deviation: f64,
) -> Option<NurbsSurface> {
    let target = |extent| crate::KernelTolerances::for_scale(extent, 1e-7).intersection_fit;
    if deviation <= target(0.0)
        || IMPORT_OFFSET_PRECISION.with(std::cell::Cell::get)
        || brep_geometry::env_read::var("BREP_OFFSET_FIT_REFINE").as_deref() == Ok("0")
    {
        return None;
    }
    let extrusion = face.surface.linear_extrusion()?;
    let profile = &extrusion.profile;
    let goal = target(crate::model_scale(
        profile.control_points.iter().filter_map(|p| p.point().ok()),
    ));
    if deviation <= goal || profile.degree < 2 {
        return None;
    }

    // The positive-weight trim hull bounds the active profile interval.
    let along_u = extrusion.profile_is_u;
    let [a, b] = profile.domain().ok()?;
    let (mut lo, mut hi) = (b, a);
    for c in face.loops.iter().flat_map(|l| &l.coedges) {
        for p in &c.pcurve.control_points {
            let uv = p.point().ok()?;
            let t = if along_u { uv.x } else { uv.y };
            if !(p.w > 0.0 && t >= a && t <= b) {
                return None;
            }
            lo = lo.min(t);
            hi = hi.max(t);
        }
    }
    if lo >= hi {
        return None;
    }

    // Compare both fits at the same points, including both ends of a
    // narrow trim that could lie between ordinary Greville check sites.
    let [s0, s1] = extrusion.sweep_domain;
    let miss = |surface: &NurbsSurface, t| {
        let s = 0.5 * (s0 + s1);
        let (u, v) = if along_u { (t, s) } else { (s, t) };
        let exact = evaluator.at(u, v, -distance).ok()?.point;
        let error = surface.evaluate(u, v).ok()?.sub(exact).length();
        error.is_finite().then_some(error)
    };

    // Limit the extra work to two local bisections. The ordinary net
    // ceiling and whole-support fit contract still apply to every round.
    let mut result = None;
    for _ in 0..2 {
        let current = result.as_ref().unwrap_or(fit);
        let (k, degree) = if along_u {
            (&current.knots_u, current.degree_u)
        } else {
            (&current.knots_v, current.degree_v)
        };
        // On span i the nonzero basis functions together cover
        // [k[i-degree], k[i+degree+1]].
        let sites: Vec<_> = (degree..k.len() - degree - 1)
            .filter(|&i| k[i] < k[i + 1] && k[i - degree] < hi && k[i + degree + 1] > lo)
            .map(|i| 0.5 * (k[i] + k[i + 1]))
            .collect();
        let basis = if along_u {
            insert_offset_fit_knots(current, &sites, &[])
        } else {
            insert_offset_fit_knots(current, &[], &sites)
        }
        .ok()?;
        let mut stop = "";
        let candidate = fit_round(&basis, evaluator, distance, &mut stop).ok()??;
        let worst = offset_fit_deviation(&candidate, evaluator, distance)
            .ok()?
            .worst();
        if !worst.is_finite() || worst > contract {
            break;
        }
        let (mut before, mut after) = (0.0_f64, 0.0_f64);
        let knots = if along_u {
            &candidate.knots_u
        } else {
            &candidate.knots_v
        };
        for span in knots.windows(2) {
            let (l, h) = (lo.max(span[0]), hi.min(span[1]));
            if l < h {
                for t in [l, 0.5 * (l + h), h] {
                    before = before.max(miss(current, t)?);
                    after = after.max(miss(&candidate, t)?);
                }
            }
        }
        if after >= before {
            break;
        }
        result = Some(candidate);
        if worst <= goal {
            break;
        }
    }
    if result.is_some() && crate::debug_flag!("BREP_DEBUG_FALLBACK_FIRES") {
        eprintln!("extrusion fit: face {}", face.id);
    }
    result
}

