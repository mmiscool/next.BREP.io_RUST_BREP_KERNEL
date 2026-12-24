//! A ruled hull of two equal perpendicular circles through each other's centres.
//! Only the correspondence between the circles needs approximation.
use crate::{
    face_from_surface, solid_from_sheets, BrepSolid, KernelRefusal, KernelStage, NurbsSurface,
    OrRefuse, Resolution, Vec3, Vec4,
};

/// The constructed hull and its positional error certificate.
#[derive(Debug)]
pub struct Oloid {
    /// Four ruled faces with circular boundary arcs.
    pub solid: BrepSolid,
    /// Upper bound on the distance between the constructed and exact
    /// surfaces, in model units, in both directions.
    pub error_bound: f64,
}

const DEGREE: usize = 8;

fn choose(n: usize, k: usize) -> usize {
    (1..=k).fold(1, |v, i| v * (n + 1 - i) / i)
}

// Bernstein coefficients on one common subinterval.
fn product(a: &[f64], b: &[f64]) -> Vec<f64> {
    let (n, m) = (a.len() - 1, b.len() - 1);
    let mut c = vec![0.; n + m + 1];
    for (i, &x) in a.iter().enumerate() {
        for (j, &y) in b.iter().enumerate() {
            c[i + j] += x * y * (choose(n, i) * choose(m, j)) as f64 / choose(n + m, i + j) as f64;
        }
    }
    c
}

fn sum(a: &[f64], b: &[f64]) -> Vec<f64> {
    debug_assert_eq!(a.len(), b.len());
    a.iter().zip(b).map(|(x, y)| x + y).collect()
}

// On the unit hull write a for the first point's x and b for the second
// point's x minus 1. Their common supporting plane has normal
// (a, y, (1-a)z) and support 1 precisely when b=a/(1-a).
// Put s=1-t and a=(t²/2-s²)/(s²+t²). In half-angle coordinates measured
// from -X on circle A and +X on B, this gives
//     p = √3 t / √(t²+4s²),     q = √3 s / √(t²+s²).
// Both functions are regular all the way to the tips.
fn rail(t: [f64; 2], second: bool) -> Option<(Vec<Vec4>, f64)> {
    let s = t.map(|v| 1. - v);
    let k = if second { 1. } else { 4. };
    let d = sum(&product(&t, &t), &product(&s, &s.map(|v| k * v)));
    let l = [d[0].sqrt(), d[2].sqrt()];
    // L is the secant of √D. Write (L + √D)^4 = P + √D Q.
    // Then P² - D Q² = (L² - D)^4, so Q/P interpolates the inverse
    // root to fourth order at both ends. Measure the actual residual.
    let (mut p, mut q) = (l.to_vec(), vec![1.]);
    for _ in 1..4 {
        (p, q) = (
            sum(&product(&l, &p), &product(&d, &q)),
            sum(&p, &product(&l, &q)),
        );
    }
    let pp = product(&p, &p);
    let dqq = product(&d, &product(&q, &q));
    let min = pp.iter().copied().fold(f64::INFINITY, f64::min);
    let max = pp.iter().chain(&dqq).copied().fold(0., f64::max);
    if !(min > 0. && max.is_finite()) {
        return None;
    }
    let residual = pp
        .iter()
        .zip(&dqq)
        .map(|(x, y)| (x - y).abs())
        .fold(0., f64::max);
    // D >= 1/2 and Q/P > 0. Rationalizing the difference bounds
    // |Q/P - 1/√D| by √2 max|P²-DQ²| / min P². The unit circle
    // chart has speed <= 2 in its half-angle coordinate.
    // For these fixed degrees each positive convolution sums <= 6
    // products with exact integer multipliers. With P,Q treated as
    // stored doubles, fewer than 64 rounded operations lie on any path
    // to DQ² or to a homogeneous pole. The absolute condition sum is
    // at most 4*max per coordinate (half-angle numerator squared <=
    // 3*max since the relevant linear factor squared is <= D).
    // Allow for subtraction, division by W >= min and both coordinates.
    let bound = (2. * 6_f64.sqrt() * residual + 4096. * f64::EPSILON * max) / min;
    let n = product(if second { &s } else { &t }, &q)
        .into_iter()
        .map(|v| v * 3_f64.sqrt())
        .collect::<Vec<_>>();
    // Positive weights and ordered rational control values give one
    // traversal of the circular arc. One end has zero angular speed.
    for i in 0..4 {
        let a = n[i] / p[i];
        let b = n[i + 1] / p[i + 1];
        let step = if second { a - b } else { b - a };
        if step < -16. * f64::EPSILON {
            return None;
        }
    }
    let nn = product(&n, &n);
    let np = product(&n, &p);
    // Stereographic circle charts in homogeneous coordinates. The
    // polynomial identity for each circle holds for every rational n/p.
    let poles = (0..=DEGREE)
        .map(|i| {
            let w = pp[i] + nn[i];
            if second {
                Vec4 {
                    x: 2. * pp[i],
                    y: 0.,
                    z: 2. * np[i],
                    w,
                }
            } else {
                Vec4 {
                    x: nn[i] - pp[i],
                    y: 2. * np[i],
                    z: 0.,
                    w,
                }
            }
        })
        .collect();
    Some((poles, bound))
}

#[derive(Default)]
struct Rulings {
    poles: Vec<[Vec4; 2]>,
    knots: Vec<f64>,
    bound: f64,
}

impl Rulings {
    fn append(&mut self, t: [f64; 2], depth: u8) -> Option<()> {
        let (a, da) = rail(t, false)?;
        let (b, db) = rail(t, true)?;
        let bound = da.max(db);
        if bound > 1e-9 {
            if depth == 0 {
                return None;
            }
            let mid = (t[0] + t[1]) * 0.5;
            self.append([t[0], mid], depth - 1)?;
            return self.append([mid, t[1]], depth - 1);
        }
        self.bound = self.bound.max(bound);
        let join = usize::from(!self.poles.is_empty());
        self.knots
            .extend(std::iter::repeat_n(t[0], DEGREE + 1 - join));
        self.poles
            .extend(a.into_iter().zip(b).skip(join).map(|(a, b)| [a, b]));
        Some(())
    }

    fn surface(&self, radius: f64, y: f64, z: f64) -> Result<NurbsSurface, KernelRefusal> {
        let net = self
            .poles
            .iter()
            .map(|pair| {
                let [a, b] = pair.map(|v| Vec4 {
                    x: radius * v.x,
                    y: y * radius * v.y,
                    z: z * radius * v.z,
                    w: v.w,
                });
                // At the two tips W_A/W_B is 64 and 4 respectively.
                // Balance the weights by an exact power of two to keep
                // the ruling parameter well conditioned at both ends.
                let a = a.scale(1. / 16.);
                vec![a, b]
            })
            .collect();
        NurbsSurface::new(DEGREE, 1, self.knots.clone(), vec![0., 0., 1., 1.], net)
            .or_refuse(KernelStage::Collect, "oloid.patch")
    }
}

/// Construct the oloid of radius `radius`. The first circle is in XY at
/// the origin and the second is in XZ centred at (radius, 0, 0).
///
/// The four rational B-spline patches are a certified approximation of
/// the developable hull. Their circular rails are rational arcs. The
/// error bound covers the whole patches, including the tips, and must
/// be strictly below the source geometry's resolution. Each ruling is
/// the straight segment between corresponding rail points, so matching
/// equal fractions of that segment bounds the error by the larger rail
/// error even when the two homogeneous weights differ.
pub fn make_oloid_brep(radius: f64) -> Result<Oloid, KernelRefusal> {
    let refuse =
        |msg: &str| KernelRefusal::unsupported(KernelStage::Collect, "oloid", msg.to_string());
    if !crate::switch!("BREP_CONSTRUCT_OLOID", true) {
        return Err(refuse("oloid construction is disabled"));
    }
    if !(radius > 0. && radius.is_finite()) {
        return Err(KernelRefusal::input(
            KernelStage::Collect,
            "oloid.radius",
            "expected a finite positive radius",
        ));
    }
    // The exact hull has the same coordinate extremes as the two discs.
    let resolution = Resolution::of_points([
        Vec3::new(-radius, -radius, -radius),
        Vec3::new(2. * radius, radius, radius),
    ])
    .ok_or_else(|| refuse("oloid extent is not representable"))?;
    let mut net = Rulings::default();
    net.append([0., 1.], 10)
        .ok_or_else(|| refuse("could not certify the oloid ruling correspondence"))?;
    net.knots.extend(std::iter::repeat_n(1., DEGREE + 1));
    let error_bound = net.bound * radius;
    if !(error_bound > 0. && error_bound < resolution.r) {
        return Err(refuse("oloid surface error exceeds the source resolution"));
    }
    let mut sheets = Vec::new();
    for (y, z) in [(1., 1.), (1., -1.), (-1., -1.), (-1., 1.)] {
        // Keep increasing parameters in the same direction on both
        // copies of every edge. Reversing a reflected chart would make
        // sewing reproject the exact rectangular trim at a singular tip.
        let mut sheet = face_from_surface(&net.surface(radius, y, z)?)?;
        if y == z {
            crate::orientation::flip_all_faces(&mut sheet)?;
        }
        sheets.push(sheet);
    }
    let solid = solid_from_sheets(&sheets, resolution.r)?;
    if solid.shells.len() != 1
        || solid.shells[0].faces.len() != 4
        || solid.edges.len() != 8
        || solid.vertices.len() != 6
        || solid.genus != 0
        || solid.edges.iter().any(|e| e.degenerate)
    {
        return Err(refuse(
            "the four oloid patches did not join along their complete edges",
        ));
    }
    Ok(Oloid { solid, error_bound })
}

