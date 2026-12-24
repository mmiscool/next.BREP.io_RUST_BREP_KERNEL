//! Polynomial roots shared by geometric intersections.
const DEGENERATE: f64 = 1e-9;

/// Real quadratic roots, in minus-square-root then plus-square-root order.
/// Linear/constant degeneracy thresholds remain the caller's responsibility.
/// A repeated root is returned twice to preserve two-branch callers.
pub fn solve_quadratic(c0: f64, c1: f64, c2: f64) -> Vec<f64> {
    if c2 == 0.0 {
        return if c1 != 0.0 { vec![-c0 / c1] } else { Vec::new() };
    }
    let discriminant = c1 * c1 - 4.0 * c2 * c0;
    if !(discriminant >= 0.0) {
        return Vec::new();
    }
    let q = -0.5 * (c1 + c1.signum() * discriminant.sqrt());
    if q == 0.0 {
        return vec![-c1 / (2.0 * c2); 2];
    }
    if c1.is_sign_negative() {
        vec![c0 / q, q / c2]
    } else {
        vec![q / c2, c0 / q]
    }
}

/// `BREP_REAL_ROOTS_QUADRATIC` (default on; `=1` on, `=check` compares): a degree-2 polynomial keeps
/// every existence and decline test of [`real_roots`] (the critical point, the near-double-root
/// decline, the bracket signs) and reads each bracketed root from the stable closed form
/// `q = -(b + sign(b)·sqrt(b² - 4ac)) / 2`, roots `c / q` and `q / a`, instead of bisecting and
/// polishing it. Either root formula divides by the larger of the two cancelling terms, so neither
/// loses digits when `b²` is close to `4ac`. A root that leaves its bracket, or a discriminant that
/// is not positive, takes the bisection. In check mode each call computes both readings, reports
/// every differing root on stderr and returns the bisection's; the point classifier also reads each
/// point both ways and reports every differing verdict (see `with_quadratic_closed_form`).
pub fn quadratic_closed_form_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_REAL_ROOTS_QUADRATIC", true)
}

thread_local! {
    static QUADRATIC_FORCED: std::cell::Cell<Option<bool>> = const { std::cell::Cell::new(None) };
}

/// The degree-2 closed form this thread is held to by
/// [`with_quadratic_closed_form`], if any (part of a memo key).
pub fn quadratic_closed_form_forcing() -> Option<bool> {
    QUADRATIC_FORCED.with(|forced| forced.get())
}

/// Runs `f` with the degree-2 closed form forced on or off on this thread, whatever the switch
/// says; the point classifier's check mode reads a point once each way through it.
pub fn with_quadratic_closed_form<R>(on: bool, f: impl FnOnce() -> R) -> R {
    let before = QUADRATIC_FORCED.with(|forced| forced.replace(Some(on)));
    let result = f();
    QUADRATIC_FORCED.with(|forced| forced.set(before));
    result
}

/// Whether this thread is inside [`with_quadratic_closed_form`].
pub fn quadratic_closed_form_forced() -> bool {
    QUADRATIC_FORCED.with(|forced| forced.get().is_some())
}

/// Real roots up to degree four; decline near-multiple roots and ill-scaled leading terms.
pub fn real_roots(coefficients: &[f64]) -> Option<Vec<f64>> {
    let forced = QUADRATIC_FORCED.with(|forced| forced.get());
    let closed = match forced {
        Some(on) => on,
        None => match quadratic_closed_form_mode() {
            crate::env_read::Mode::Off => false,
            crate::env_read::Mode::On => true,
            crate::env_read::Mode::Check => {
                let bisected = real_roots_with(coefficients, false);
                let closed = real_roots_with(coefficients, true);
                let same = match (&bisected, &closed) {
                    (Some(a), Some(b)) => {
                        a.len() == b.len() && a.iter().zip(b).all(|(x, y)| x.to_bits() == y.to_bits())
                    }
                    (None, None) => true,
                    _ => false,
                };
                if !same {
                    eprintln!(
                        "poly.real_roots_quadratic_check DIFFERS coefficients={coefficients:?} bisected={bisected:?} closed={closed:?}"
                    );
                }
                return bisected;
            }
        },
    };
    real_roots_dispatch(coefficients, closed)
}

/// [`real_roots_with`], or its stack-buffer twin under `BREP_REAL_ROOTS_INLINE`.
fn real_roots_dispatch(coefficients: &[f64], closed: bool) -> Option<Vec<f64>> {
    let mode = real_roots_inline_mode();
    if mode == crate::env_read::Mode::Off || coefficients.len() > INLINE_CAPACITY {
        return real_roots_with(coefficients, closed);
    }
    let inline = real_roots_inline(coefficients, closed).map(|roots| roots.to_vec());
    if mode == crate::env_read::Mode::Check {
        let kept = real_roots_with(coefficients, closed);
        let bits = |roots: &Option<Vec<f64>>| roots.as_ref().map(|roots| roots.iter().map(|r| r.to_bits()).collect::<Vec<_>>());
        if bits(&kept) != bits(&inline) {
            eprintln!("poly.real_roots_inline_check DIFFERS coefficients={coefficients:?} vector={kept:?} inline={inline:?}");
        }
        return kept;
    }
    inline
}

fn real_roots_with(coefficients: &[f64], closed_form: bool) -> Option<Vec<f64>> {
    let mut coefficients: Vec<f64> = coefficients.to_vec();
    if coefficients.iter().any(|c| !c.is_finite()) {
        return None;
    }
    let largest = coefficients.iter().fold(0.0_f64, |m, c| m.max(c.abs()));
    if !(largest > 0.0) {
        return None;
    }
    let leading = *coefficients.last()?;
    if leading.abs() <= DEGENERATE * largest {
        return None;
    }
    while coefficients.len() > 1 && coefficients.last() == Some(&0.0) {
        coefficients.pop();
    }
    let degree = coefficients.len() - 1;
    if degree == 0 {
        return Some(Vec::new());
    }
    let evaluate = |s: f64| coefficients.iter().rev().fold(0.0, |acc, c| acc * s + c);
    let terms = |s: f64| coefficients.iter().enumerate().fold(0.0, |acc, (i, c)| acc + (c * s.powi(i as i32)).abs());
    if degree == 1 {
        return Some(vec![-coefficients[0] / coefficients[1]]);
    }
    // Cauchy's bound on the root magnitude.
    let bound = 1.0 + coefficients[..degree].iter().map(|c| (c / leading).abs()).fold(0.0, f64::max);
    let derivative: Vec<f64> = coefficients.iter().enumerate().skip(1).map(|(i, c)| c * i as f64).collect();
    let mut critical = real_roots_with(&derivative, closed_form)?;
    critical.retain(|c| c.abs() <= bound);
    critical.sort_by(f64::total_cmp);
    let mut nodes = vec![-bound];
    nodes.extend(critical.iter().copied());
    nodes.push(bound);
    // A critical value at zero is a double root: decline.
    for &c in &critical {
        if evaluate(c).abs() <= DEGENERATE * terms(c).max(largest * DEGENERATE) {
            return None;
        }
    }
    // `BREP_REAL_ROOTS_QUADRATIC`: with the critical point kept, nodes are [-bound, critical, bound],
    // the smaller root left of the critical point and the larger right of it.
    let closed = if closed_form && degree == 2 && nodes.len() == 3 {
        let (c0, c1, c2) = (coefficients[0], coefficients[1], coefficients[2]);
        let discriminant = c1 * c1 - 4.0 * c2 * c0;
        let q = -0.5 * (c1 + c1.signum() * discriminant.sqrt());
        if discriminant > 0.0 && q != 0.0 {
            let (a, b) = (c0 / q, q / c2);
            Some(if a <= b { [a, b] } else { [b, a] })
        } else {
            None
        }
    } else {
        None
    };
    let mut roots = Vec::new();
    for (index, pair) in nodes.windows(2).enumerate() {
        let (mut lo, mut hi) = (pair[0], pair[1]);
        let (mut f_lo, f_hi) = (evaluate(lo), evaluate(hi));
        if f_lo == 0.0 {
            roots.push(lo);
            continue;
        }
        if f_lo.signum() == f_hi.signum() {
            continue;
        }
        if let Some(pair_roots) = closed {
            let root = pair_roots[index];
            if root.is_finite() && root >= pair[0] && root <= pair[1] {
                roots.push(root);
                continue;
            }
        }
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if mid <= lo || mid >= hi {
                break;
            }
            let f_mid = evaluate(mid);
            if f_mid == 0.0 {
                lo = mid;
                hi = mid;
                break;
            }
            if f_mid.signum() == f_lo.signum() {
                lo = mid;
                f_lo = f_mid;
            } else {
                hi = mid;
            }
        }
        let mut root = 0.5 * (lo + hi);
        for _ in 0..3 {
            let slope = derivative.iter().rev().fold(0.0, |acc, c| acc * root + c);
            if slope == 0.0 {
                break;
            }
            let next = root - evaluate(root) / slope;
            if !next.is_finite() || next < pair[0] || next > pair[1] {
                break;
            }
            root = next;
        }
        roots.push(root);
    }
    if let Some(&last) = nodes.last() {
        if evaluate(last) == 0.0 {
            roots.push(last);
        }
    }
    Some(roots)
}

/// `BREP_REAL_ROOTS_INLINE` (default on; `=0` off, `=check` compares): [`real_roots`] reads its
/// polynomial, derivatives, critical points, bracket nodes and roots in fixed buffers on the stack
/// ([`real_roots_inline`], the same steps in the same order, so the same bits) instead of a heap
/// vector per stage; only the returned roots are allocated. A polynomial of more than
/// [`INLINE_CAPACITY`] coefficients takes the vector path. In check mode both run, every root list
/// that differs in a bit is reported on stderr (`poly.real_roots_inline_check DIFFERS`), and the
/// vector path's answer is returned.
pub fn real_roots_inline_mode() -> crate::env_read::Mode {
    crate::mode_switch!("BREP_REAL_ROOTS_INLINE", true)
}

const INLINE_CAPACITY: usize = 8;

/// A vector of at most [`INLINE_CAPACITY`] values on the stack.
#[derive(Clone, Copy)]
struct Inline {
    values: [f64; INLINE_CAPACITY],
    len: usize,
}

impl Inline {
    fn new() -> Self {
        Self { values: [0.0; INLINE_CAPACITY], len: 0 }
    }
    fn one(value: f64) -> Self {
        let mut out = Self::new();
        out.push(value);
        out
    }
    fn from_slice(values: &[f64]) -> Option<Self> {
        if values.len() > INLINE_CAPACITY {
            return None;
        }
        let mut out = Self::new();
        out.values[..values.len()].copy_from_slice(values);
        out.len = values.len();
        Some(out)
    }
    fn push(&mut self, value: f64) {
        self.values[self.len] = value;
        self.len += 1;
    }
    fn pop(&mut self) {
        self.len -= 1;
    }
    fn last(&self) -> Option<&f64> {
        self[..].last()
    }
    fn retain(&mut self, keep: impl Fn(&f64) -> bool) {
        let mut kept = 0;
        for i in 0..self.len {
            if keep(&self.values[i]) {
                self.values[kept] = self.values[i];
                kept += 1;
            }
        }
        self.len = kept;
    }
}

impl std::ops::Deref for Inline {
    type Target = [f64];
    fn deref(&self) -> &[f64] {
        &self.values[..self.len]
    }
}

impl std::ops::DerefMut for Inline {
    fn deref_mut(&mut self) -> &mut [f64] {
        &mut self.values[..self.len]
    }
}

/// [`real_roots_with`] on stack buffers: the same steps in the same order. `None` also when the
/// polynomial does not fit, which the caller tells apart by its length.
fn real_roots_inline(coefficients: &[f64], closed_form: bool) -> Option<Inline> {
    let mut coefficients = Inline::from_slice(coefficients)?;
    if coefficients.iter().any(|c| !c.is_finite()) {
        return None;
    }
    let largest = coefficients.iter().fold(0.0_f64, |m, c| m.max(c.abs()));
    if !(largest > 0.0) {
        return None;
    }
    let leading = *coefficients.last()?;
    if leading.abs() <= DEGENERATE * largest {
        return None;
    }
    while coefficients.len() > 1 && coefficients.last() == Some(&0.0) {
        coefficients.pop();
    }
    let degree = coefficients.len() - 1;
    if degree == 0 {
        return Some(Inline::new());
    }
    let evaluate = |s: f64| coefficients.iter().rev().fold(0.0, |acc, c| acc * s + c);
    let terms = |s: f64| coefficients.iter().enumerate().fold(0.0, |acc, (i, c)| acc + (c * s.powi(i as i32)).abs());
    if degree == 1 {
        return Some(Inline::one(-coefficients[0] / coefficients[1]));
    }
    // Cauchy's bound on the root magnitude.
    let bound = 1.0 + coefficients[..degree].iter().map(|c| (c / leading).abs()).fold(0.0, f64::max);
    let mut derivative = Inline::new();
    for (i, c) in coefficients.iter().enumerate().skip(1) {
        derivative.push(c * i as f64);
    }
    let mut critical = real_roots_inline(&derivative, closed_form)?;
    critical.retain(|c| c.abs() <= bound);
    critical.sort_by(f64::total_cmp);
    let mut nodes = Inline::one(-bound);
    for &c in critical.iter() {
        nodes.push(c);
    }
    nodes.push(bound);
    // A critical value at zero is a double root: decline.
    for &c in critical.iter() {
        if evaluate(c).abs() <= DEGENERATE * terms(c).max(largest * DEGENERATE) {
            return None;
        }
    }
    // `BREP_REAL_ROOTS_QUADRATIC`: with the critical point kept, nodes are [-bound, critical, bound],
    // the smaller root left of the critical point and the larger right of it.
    let closed = if closed_form && degree == 2 && nodes.len() == 3 {
        let (c0, c1, c2) = (coefficients[0], coefficients[1], coefficients[2]);
        let discriminant = c1 * c1 - 4.0 * c2 * c0;
        let q = -0.5 * (c1 + c1.signum() * discriminant.sqrt());
        if discriminant > 0.0 && q != 0.0 {
            let (a, b) = (c0 / q, q / c2);
            Some(if a <= b { [a, b] } else { [b, a] })
        } else {
            None
        }
    } else {
        None
    };
    let mut roots = Inline::new();
    for (index, pair) in nodes.windows(2).enumerate() {
        let (mut lo, mut hi) = (pair[0], pair[1]);
        let (mut f_lo, f_hi) = (evaluate(lo), evaluate(hi));
        if f_lo == 0.0 {
            roots.push(lo);
            continue;
        }
        if f_lo.signum() == f_hi.signum() {
            continue;
        }
        if let Some(pair_roots) = closed {
            let root = pair_roots[index];
            if root.is_finite() && root >= pair[0] && root <= pair[1] {
                roots.push(root);
                continue;
            }
        }
        for _ in 0..200 {
            let mid = 0.5 * (lo + hi);
            if mid <= lo || mid >= hi {
                break;
            }
            let f_mid = evaluate(mid);
            if f_mid == 0.0 {
                lo = mid;
                hi = mid;
                break;
            }
            if f_mid.signum() == f_lo.signum() {
                lo = mid;
                f_lo = f_mid;
            } else {
                hi = mid;
            }
        }
        let mut root = 0.5 * (lo + hi);
        for _ in 0..3 {
            let slope = derivative.iter().rev().fold(0.0, |acc, c| acc * root + c);
            if slope == 0.0 {
                break;
            }
            let next = root - evaluate(root) / slope;
            if !next.is_finite() || next < pair[0] || next > pair[1] {
                break;
            }
            root = next;
        }
        roots.push(root);
    }
    if let Some(&last) = nodes.last() {
        if evaluate(last) == 0.0 {
            roots.push(last);
        }
    }
    Some(roots)
}


