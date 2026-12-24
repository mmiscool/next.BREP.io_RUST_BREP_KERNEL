//! A tangential march can track both carriers within tolerance yet drift
//! far along their common normal section. Only use an exchanged boundary
//! alone when it covers the entire intersection of the two patches.
use brep_geometry::{recognize_partial_cylinder, NurbsCurve, NurbsSurface, Vec3, Vec4};

fn bezier(s: &NurbsSurface) -> bool {
    let clamped = |k: &[f64], d: usize| {
        (1..=16).contains(&d)
            && k.len() == 2 * (d + 1)
            && k[0].is_finite()
            && k[d + 1].is_finite()
            && k[0] < k[d + 1]
            && k[..=d].iter().all(|x| *x == k[0])
            && k[d + 1..].iter().all(|x| *x == k[d + 1])
    };
    clamped(&s.knots_u, s.degree_u)
        && clamped(&s.knots_v, s.degree_v)
        && s.control_points.len() == s.degree_u + 1
        && s.control_points.iter().all(|row| {
            row.len() == s.degree_v + 1
                && row
                    .iter()
                    .all(|p| p.w > 0. && [p.x, p.y, p.z, p.w].iter().all(|v| v.is_finite()))
        })
}

// Q(H) = sum sign * (row.H)^2 for homogeneous H. Keep linear forms
// factored to avoid cancellation when a translated quadric is expanded.
struct Quadric(Vec<(f64, [f64; 4])>);

#[derive(Clone, Copy, Default)]
struct Coeff {
    value: f64,
    error: f64,
}

fn binomial(n: usize, k: usize) -> f64 {
    (1..=k).fold(1., |a, i| a * (n + 1 - i) as f64 / i as f64)
}

impl Quadric {
    fn cylinder(s: &NurbsSurface) -> Option<Self> {
        let c = recognize_partial_cylinder(s)?;
        let row = |v: Vec3| [v.x, v.y, v.z, -v.dot(c.frame.origin)];
        Some(Self(vec![
            (1., row(c.frame.x_axis)),
            (1., row(c.frame.y_axis)),
            (-1., [0., 0., 0., c.radius]),
        ]))
    }

    // Polarize Q and convolve the two tensor-product Bernstein nets.
    // The binomial ratios are positive and sum to one for each coefficient.
    fn coefficients(&self, s: &NurbsSurface) -> Option<Vec<Vec<Coeff>>> {
        let (m, n) = (s.degree_u, s.degree_v);
        let mut out = vec![vec![Coeff::default(); 2 * n + 1]; 2 * m + 1];
        let mut poles = Vec::new();
        for (i, row) in s.control_points.iter().enumerate() {
            for (j, p) in row.iter().enumerate() {
                let h = [p.x, p.y, p.z, p.w];
                let forms = self
                    .0
                    .iter()
                    .map(|(_, a)| {
                        a.iter()
                            .zip(h)
                            .fold((0., 0.), |(v, b), (x, y)| (v + x * y, b + (x * y).abs()))
                    })
                    .collect::<Vec<_>>();
                poles.push((i, j, binomial(m, i) * binomial(n, j), forms));
            }
        }
        for &(i, j, a, ref x) in &poles {
            for &(k, l, b, ref y) in &poles {
                let c = &mut out[i + k][j + l];
                let weight = a * b / (binomial(2 * m, i + k) * binomial(2 * n, j + l));
                for ((&(sign, _), p), q) in self.0.iter().zip(x).zip(y) {
                    c.value += weight * sign * p.0 * q.0;
                    c.error += weight * sign.abs() * p.1 * q.1;
                }
            }
        }
        // At most one term per pole and form per coefficient. Through
        // degree 32 all binomials are exact. Two 4-term dots, ratio and
        // products take <32 more operations along any path. EPSILON is
        // twice unit roundoff, enclosing gamma_k and the absolute sum.
        let factor = (32 + poles.len() * self.0.len()) as f64 * f64::EPSILON;
        for c in out.iter_mut().flatten() {
            c.error *= factor;
            if !(c.value.is_finite() && c.error.is_normal()) {
                return None;
            }
        }
        Some(out)
    }

    // Maximum change of Q over an r-ball about any point of the
    // positive-weight hull, using |(a+d)^2-a^2| <= |d|(2|a|+|d|).
    fn margin(&self, s: &NurbsSurface, r: f64) -> Option<f64> {
        let mut limit = 0.;
        for &(sign, [x, y, z, w]) in &self.0 {
            let a = Vec3::new(x, y, z);
            let mut max = 0_f64;
            for p in s.control_points.iter().flatten() {
                let h = p.point().ok()?;
                let v = a.dot(h) + w;
                let err = 8.
                    * f64::EPSILON
                    * ((a.x * h.x).abs() + (a.y * h.y).abs() + (a.z * h.z).abs() + w.abs());
                if !v.is_finite() || !err.is_finite() {
                    return None;
                }
                max = max.max(v.abs() + err);
            }
            let d = r * a.length();
            limit += sign.abs() * d * (2. * max + d);
        }
        Some(limit * (1. + 32. * f64::EPSILON))
    }

    fn covers(&self, s: &NurbsSurface, curve: &NurbsCurve, r: f64) -> Option<f64> {
        use brep_geometry::certified_planar::ruling::same_curve;
        let (m, n) = (s.degree_u, s.degree_v);
        let c = self.coefficients(s)?;
        let ends = [
            curve.control_points.first()?.point().ok()?,
            curve.control_points.last()?.point().ok()?,
        ];
        let at_end = |q: Vec4| {
            q.point().ok().and_then(|p| {
                ends.iter()
                    .position(|e| e.sub(p).length() <= r.min(32. * f64::EPSILON * e.length()))
            })
        };
        let mut found = false;
        let mut far_min = f64::INFINITY;
        let mut sign = 0.;
        let mut roundoff = 0_f64;
        for x in c.iter().flatten() {
            roundoff = roundoff.max(2. * x.error);
            if x.value.abs() <= x.error {
                continue;
            }
            if sign == 0. {
                sign = x.value.signum();
            }
            if !(x.value * sign > x.error) {
                return None;
            }
        }
        // Every Bernstein basis is strictly positive in the interior.
        // Only the four sides and individual corners can still vanish.
        for (u, last) in [(true, false), (true, true), (false, false), (false, true)] {
            let net = if u {
                s.iso_curve_u(s.knots_u[if last { m + 1 } else { 0 }])
            } else {
                s.iso_curve_v(s.knots_v[if last { n + 1 } else { 0 }])
            }
            .ok()?;
            let side: Vec<_> = if u {
                c[if last { 2 * m } else { 0 }].clone()
            } else {
                c.iter()
                    .map(|row| row[if last { 2 * n } else { 0 }])
                    .collect()
            };
            let zero = side.iter().all(|v| v.value.abs() <= v.error);
            if same_curve(&net, curve) {
                if found || !zero {
                    return None;
                }
                found = true;
            } else if zero {
                // An entire parameter side may map to a pole of the rim.
                let pole = at_end(net.control_points[0])?;
                if !net.control_points.iter().all(|p| at_end(*p) == Some(pole)) {
                    return None;
                }
            }
        }
        if !found {
            return None;
        }
        for i in [0, 2 * m] {
            for j in [0, 2 * n] {
                let v = c[i][j];
                if v.value.abs() <= v.error {
                    at_end(s.control_points[i / 2][j / 2])?;
                } else {
                    far_min = far_min.min(sign * v.value - v.error);
                }
            }
        }
        // On each half-by-half parameter cell away from the rim and
        // its collapsed sides the outer corner basis is >= 2^(-2m-2n).
        let weight = s
            .control_points
            .iter()
            .flatten()
            .map(|p| p.w)
            .fold(0., f64::max);
        let bound = far_min * 0.25_f64.powi((m + n) as i32) - roundoff;
        let ratio = bound / (self.margin(s, r)? * weight * weight);
        (ratio.is_finite() && ratio > 1.).then_some(ratio)
    }
}

pub(in crate::imprint) fn exchanged(
    surfaces: [&NurbsSurface; 2],
    spans: &[(NurbsCurve, f64, f64)],
    run: &[Vec3],
    r: f64,
) -> Option<f64> {
    let [(curve, a, b)] = spans else {
        return None;
    };
    if !(r > 0. && r.is_finite()) || run.len() < 3 || curve.domain().ok()? != [a.min(*b), a.max(*b)]
    {
        return None;
    }
    let end = run.len() - 1;
    // Only displace a run that stopped short of a known rim corner
    // within its last step and reached the opposite endpoint.
    let mut witness = false;
    for (i, j) in [(0, 1), (end, end - 1)] {
        for (t, u) in [(*a, *b), (*b, *a)] {
            let gap = curve.evaluate(t).ok()?.sub(run[i]);
            let step = run[i].sub(run[j]);
            if gap.length() > r
                && gap.dot(step) > 0.
                && 2. * gap.length() < step.length()
                && curve.evaluate(u).ok()?.sub(run[end - i]).length() <= r
            {
                witness = true;
            }
        }
    }
    if !witness || !surfaces.into_iter().all(bezier) {
        return None;
    }
    for [carrier, patch] in [surfaces, [surfaces[1], surfaces[0]]] {
        let Some(q) = Quadric::cylinder(carrier) else {
            continue;
        };
        if q.coefficients(carrier)?
            .iter()
            .flatten()
            .all(|v| v.value.abs() <= v.error)
        {
            if let Some(ratio) = q.covers(patch, curve, r) {
                return Some(ratio);
            }
        }
    }
    None
}

