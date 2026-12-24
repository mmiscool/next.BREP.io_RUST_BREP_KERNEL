//! Basis rows shared by the closed wall's fixed section probes.
use crate::curve::{basis_functions_into, knot_clamp, knot_find_span, MAX_STACK_DEGREE, MAX_STACK_ORDER};
use crate::{NurbsSurface, Vec3, Vec4};

pub(super) struct Row {
    collapsed: Vec<Vec4>,
}

pub(super) struct Basis {
    span: usize,
    values: [f64; MAX_STACK_ORDER],
}

fn basis(knots: &[f64], degree: usize, parameter: f64) -> Basis {
    let parameter = knot_clamp(knots, degree, parameter);
    let span = knot_find_span(knots, degree, parameter);
    let mut values = [0.0; MAX_STACK_ORDER];
    basis_functions_into(knots, degree, span, parameter, &mut values);
    Basis { span, values }
}

/// Bound to one immutable, validated patch and its fixed section parameters.
/// Rows share basis construction and the u-direction sums across the fixed
/// v sections; each point still divides by its weight.
pub(super) struct WallSamples<'a> {
    surface: &'a NurbsSurface,
    sections: Vec<Basis>,
}

impl<'a> WallSamples<'a> {
    pub(super) fn new(surface: &'a NurbsSurface, sections: &[f64]) -> Option<Self> {
        surface.domain_u().ok()?;
        if surface.degree_u > MAX_STACK_DEGREE || surface.degree_v > MAX_STACK_DEGREE { return None; }
        let sections = sections.iter().map(|&v| basis(&surface.knots_v, surface.degree_v, v)).collect();
        Some(Self { surface, sections })
    }

    pub(super) fn row(&self, u: f64) -> Row {
        let surface = self.surface;
        let basis = basis(&surface.knots_u, surface.degree_u, u);
        // Tensor-product factorization is the compact-row representation.
        // All section points and wall checks are retained.
        let mut collapsed = vec![Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 }; surface.control_points[0].len()];
        for (i, value) in basis.values[..=surface.degree_u].iter().enumerate() {
            for (column, control) in collapsed.iter_mut().zip(&surface.control_points[basis.span-surface.degree_u+i]) {
                *column = column.add(control.scale(*value));
            }
        }
        Row { collapsed }
    }

    pub(super) fn point(&self, row: &Row, section: usize) -> Result<Vec3, String> {
        let surface = self.surface;
        let column = &self.sections[section];
        let mut point = Vec4 { x: 0.0, y: 0.0, z: 0.0, w: 0.0 };
        for (j, value) in column.values[..=surface.degree_v].iter().enumerate() {
            point = point.add(row.collapsed[column.span-surface.degree_v+j].scale(*value));
        }
        point.point()
    }
}

