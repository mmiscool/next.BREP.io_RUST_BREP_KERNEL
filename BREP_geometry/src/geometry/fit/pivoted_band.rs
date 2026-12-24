//! A support track can have thousands of stations. If the ordinary band
//! pass misses its residual, pivot inside the band instead of expanding
//! the same system to a square matrix.

use super::{solve_band_storage, solve_collocation_banded, solve_dense, CollocationBand};

/// Same first pass, residual and partial-pivoting fallback as
/// [`solve_collocation_banded`], for long, narrow collocation systems.
/// Only the storage and the work on structural zeroes change.
pub fn solve_collocation_banded_pivoted(
    band: &CollocationBand,
    rhs: &[f64],
) -> Result<Vec<f64>, String> {
    let n = rhs.len();
    let w = band.bandwidth;
    if n < 256 || n != band.count || w > 8 {
        return solve_collocation_banded(band, rhs);
    }
    if let Ok(solution) = solve_band_storage(band, rhs) {
        let scale = rhs.iter().fold(0.0_f64, |m, v| m.max(v.abs()));
        let mut residual = 0.0_f64;
        for row in 0..n {
            let mut accumulated = 0.0;
            for col in row.saturating_sub(w)..(row + w + 1).min(n) {
                accumulated += band.get(row, col) * solution[col];
            }
            residual = residual.max((accumulated - rhs[row]).abs());
        }
        if residual <= 1e-9 * scale.max(1.0) {
            return Ok(solution);
        }
    }
    let answer = pivot(band, rhs);
    if crate::env_read::var_os("BREP_DEBUG_PIVOTED_BAND").is_some() {
        eprintln!("fit.pivoted_band n={n} w={w} dense={}", answer.is_none());
    }
    answer.unwrap_or_else(|| solve_dense(band.to_dense(), rhs.to_vec()))
}

// None means that omitting arithmetic outside the band is unsafe. The
// structural zeroes in the matrix must stay +0, even after elimination.
// A finite product subtracted from +0 cannot produce -0 unless the
// operation is fused. Use the same separate multiply and subtract as dense.
fn pivot(band: &CollocationBand, rhs: &[f64]) -> Option<Result<Vec<f64>, String>> {
    let n = band.count;
    let w = band.bandwidth;
    let mut scale = 0.0_f64;
    for &v in &band.data {
        if !v.is_finite() || v.to_bits() == (-0.0_f64).to_bits() {
            return None;
        }
        scale = scale.max(v.abs());
    }
    if !rhs.iter().all(|v| v.is_finite()) {
        return None;
    }

    // At column c, the only possible pivots are rows c..=c+w. Each
    // came from a row no further down than c+w, so even after swaps its
    // last possible nonzero is c+2w. The active portions of both rows
    // fit in the window [row-w, row+2w]. Earlier columns are never read.
    let width = 3 * w + 1;
    let mut a = vec![0.; n * width];
    for (dst, src) in a
        .chunks_exact_mut(width)
        .zip(band.data.chunks_exact(2 * w + 1))
    {
        dst[..src.len()].copy_from_slice(src);
    }
    let at = |row: usize, col: usize| row * width + col + w - row;
    let mut b = rhs.to_vec();
    let mut clear_negative_zero = false;
    for c in 0..n {
        let bottom = (c + w).min(n - 1);
        let right = (c + 2 * w).min(n - 1);
        // A row below the window has only seen factors of +0/diagonal.
        // A negative-zero product turns an untouched RHS of -0 into +0.
        // Apply that cumulative effect once, when the row enters.
        if c + w < n && clear_negative_zero && b[bottom] == 0.0 {
            b[bottom] = 0.0;
        }
        let p = (c..=bottom).max_by(|&i, &j| a[at(i, c)].abs().total_cmp(&a[at(j, c)].abs()))?;
        if a[at(p, c)].abs() <= 1e-13 * scale {
            return Some(Err("solve_dense: singular matrix".into()));
        }
        if p != c {
            for j in c..=right {
                a.swap(at(p, j), at(c, j));
            }
            b.swap(p, c);
        }
        let diag = a[at(c, c)];
        clear_negative_zero |= (0.0 / diag * b[c]).is_sign_negative();
        for i in c + 1..=bottom {
            let factor = a[at(i, c)] / diag;
            for j in c + 1..=right {
                a[at(i, j)] -= factor * a[at(c, j)];
                if !a[at(i, j)].is_finite() {
                    return None;
                }
            }
            b[i] -= factor * b[c];
            if !b[i].is_finite() {
                return None;
            }
        }
    }

    let mut x = vec![0.; n];
    let mut last_positive_sign = None;
    for i in (0..n).rev() {
        let right = (i + 2 * w).min(n - 1);
        let mut sum: f64 = (i + 1..=right).map(|j| a[at(i, j)] * x[j]).sum();
        // Adding the omitted zero tail changes -0 to +0 iff any product
        // has positive sign. All coefficients in that tail are +0.
        if sum == 0.0 && last_positive_sign.is_some_and(|j| j > right) {
            sum = 0.0;
        }
        x[i] = (b[i] - sum) / a[at(i, i)];
        if !x[i].is_finite() {
            return None;
        }
        if x[i].is_sign_positive() && last_positive_sign.is_none() {
            last_positive_sign = Some(i);
        }
    }
    Some(Ok(x))
}

