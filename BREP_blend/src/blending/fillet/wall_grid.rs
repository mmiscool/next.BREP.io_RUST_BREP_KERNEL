//! Every line in one direction of the fold check has the same sample
//! parameters. Prepare their basis rows once, then one transverse row per
//! line. Keep the u-then-v accumulation and the single final division of
//! NurbsSurface::evaluate, including for lines in the v direction.
use super::WALL_LOOP_SAMPLES;
use crate::curve::{basis_functions_into, knot_clamp, knot_find_span, MAX_STACK_ORDER};
use crate::{NurbsSurface, Vec3, Vec4};

struct Basis {
    start: usize,
    values: [f64; 4],
}

fn basis(knots: &[f64], degree: usize, t: f64) -> Option<Basis> {
    if !t.is_finite() {
        return None;
    }
    let t = knot_clamp(knots, degree, t);
    let span = knot_find_span(knots, degree, t);
    let mut values = [0.0; MAX_STACK_ORDER];
    basis_functions_into(knots, degree, span, t, &mut values);
    Some(Basis {
        start: span - degree,
        values: [values[0], values[1], values[2], values[3]],
    })
}

pub(super) struct Grid<'a> {
    surface: &'a NurbsSurface,
    along_u: bool,
    rows: Vec<(f64, Basis)>,
}

impl<'a> Grid<'a> {
    /// The caller has read both domains, which validates the patch.
    pub(super) fn prepare(surface: &'a NurbsSurface, along_u: bool, from: f64, to: f64) -> Option<Self> {
        if !crate::switch!("BREP_BLEND_WALL_GRID", true) || !matches!((surface.degree_u, surface.degree_v), (1..=3, 1..=3)) {
            return None;
        }
        let (knots, degree) = if along_u {
            (&surface.knots_u, surface.degree_u)
        } else {
            (&surface.knots_v, surface.degree_v)
        };
        let rows = (0..=WALL_LOOP_SAMPLES)
            .map(|k| {
                let t = from + (to - from) * k as f64 / WALL_LOOP_SAMPLES as f64;
                Some((t, basis(knots, degree, t)?))
            })
            .collect::<Option<_>>()?;
        Some(Self { surface, along_u, rows })
    }

    pub(super) fn line(&self, line: f64) -> Option<Vec<(f64, Vec3)>> {
        let s = self.surface;
        let fixed = if self.along_u {
            basis(&s.knots_v, s.degree_v, line)?
        } else {
            basis(&s.knots_u, s.degree_u, line)?
        };
        let mut points = Vec::with_capacity(self.rows.len());
        for (t, row) in &self.rows {
            let (u, v) = if self.along_u { (row, &fixed) } else { (&fixed, row) };
            let mut point = Vec4 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
                w: 0.0,
            };
            for i in 0..=s.degree_u {
                let controls = &s.control_points[u.start + i];
                for j in 0..=s.degree_v {
                    point = point.add(controls[v.start + j].scale(u.values[i] * v.values[j]));
                }
            }
            points.push((*t, point.point().ok()?));
        }
        if crate::profile::profile_enabled() {
            static USED: std::sync::Once = std::sync::Once::new();
            USED.call_once(|| eprintln!("blend.wall_grid used"));
        }
        Some(points)
    }
}

