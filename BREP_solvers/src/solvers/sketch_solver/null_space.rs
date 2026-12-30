//! The null space of a sketch's constraint Jacobian, by the groups of
//! coordinates its rows tie together.
//!
//! Most sketches are many small groups: a free line shares no row with the
//! next, and only an arc's implied row ties its three points. The elimination
//! over the whole matrix spends its time on the zeros between them. Here each
//! row is kept over its own group's columns alone, and nothing else changes:
//! the columns are taken in the same order, the pivot is the same row (a row of
//! another group holds an exact zero there, so it is never the largest), the
//! tolerance is measured against the whole matrix, and a row's place in the
//! whole matrix, which decides between equal pivots, is carried along. The
//! result is the whole elimination's, digit for digit.

/// Which free columns are tied together by rows of a matrix, directly or
/// through others. A column in no row is a group of its own.
pub(super) struct ColumnGroups {
    /// Each column's group and its place in that group's `columns`.
    pub(super) of: Vec<(usize, usize)>,
    /// Each group's columns, ascending.
    pub(super) columns: Vec<Vec<usize>>,
}

impl ColumnGroups {
    /// The groups of the rows of `a` over `n` columns.
    fn of_rows(a: &[Vec<f64>], n: usize) -> Self {
        let mut parent: Vec<usize> = (0..n).collect();
        fn root(parent: &mut [usize], mut c: usize) -> usize {
            while parent[c] != c {
                parent[c] = parent[parent[c]];
                c = parent[c];
            }
            c
        }
        for row in a {
            let mut first = None;
            for c in (0..n).filter(|&c| row[c] != 0.0) {
                let r = root(&mut parent, c);
                let f = *first.get_or_insert(r);
                let f = root(&mut parent, f);
                parent[r.max(f)] = r.min(f);
            }
        }
        let mut of = vec![(0, 0); n];
        let mut columns: Vec<Vec<usize>> = Vec::new();
        for c in 0..n {
            // A root is its group's lowest column, so it is met first.
            let r = root(&mut parent, c);
            let group = if r == c {
                columns.push(Vec::new());
                columns.len() - 1
            } else {
                of[r].0
            };
            of[c] = (group, columns[group].len());
            columns[group].push(c);
        }
        Self { of, columns }
    }

    /// All `n` columns as one group.
    fn whole(n: usize) -> Self {
        Self { of: (0..n).map(|c| (0, c)).collect(), columns: vec![(0..n).collect()] }
    }

    /// The group a row lies in; none for a row of zeros.
    pub(super) fn of_row(&self, row: &[f64]) -> Option<usize> {
        row.iter().position(|&v| v != 0.0).map(|c| self.of[c].0)
    }
}

/// A row of a matrix whose other columns are zero.
pub(super) struct Row {
    /// Its place among all the matrix's rows.
    place: usize,
    values: Vec<f64>,
}

/// One column of [`row_reduce`](crate::solver_linear_algebra::row_reduce) over
/// the rows that are not zero in it: the pivot is swapped to `place`, scaled,
/// and taken out of the others. Returns its index in `rows` and the place it
/// had, or none when the column has no pivot.
fn reduce_column(rows: &mut [Row], place: usize, column: usize, tol: f64) -> Option<(usize, usize)> {
    let standing = rows.iter().position(|r| r.place == place);
    let mut best = standing.map_or(0.0, |k| rows[k].values[column].abs());
    let mut pivot = standing;
    for (k, row) in rows.iter().enumerate() {
        let v = row.values[column].abs();
        if row.place > place && (v > best || (v == best && v > 0.0 && pivot.is_some_and(|p| row.place < rows[p].place))) {
            best = v;
            pivot = Some(k);
        }
    }
    if best <= tol {
        return None;
    }
    let pivot = pivot?;
    let from = rows[pivot].place;
    if let Some(k) = standing {
        rows[k].place = from;
    }
    rows[pivot].place = place;
    let mut values = std::mem::take(&mut rows[pivot].values);
    let scale = values[column];
    for v in &mut values {
        *v /= scale;
    }
    for (_, row) in rows.iter_mut().enumerate().filter(|&(k, _)| k != pivot) {
        let f = row.values[column];
        if f != 0.0 {
            for (v, p) in row.values.iter_mut().zip(&values) {
                *v -= f * p;
            }
        }
    }
    rows[pivot].values = values;
    Some((pivot, from))
}

/// The largest magnitude in `rows` times `relative`, or `relative` alone for
/// rows of zeros.
fn tolerance<'a>(rows: impl Iterator<Item = &'a [f64]>, relative: f64) -> f64 {
    let largest = rows.flatten().fold(0.0f64, |m, v| if v.abs() > m { v.abs() } else { m });
    if largest > 0.0 { relative * largest } else { relative }
}

/// One direction of a null space: zero outside its group's columns.
pub(super) struct Direction {
    pub(super) group: usize,
    /// Its values at the group's columns.
    pub(super) values: Vec<f64>,
}

impl Direction {
    /// Its value at the whole matrix's column `c`.
    pub(super) fn at(&self, groups: &ColumnGroups, c: usize) -> f64 {
        let (group, k) = groups.of[c];
        if group == self.group { self.values[k] } else { 0.0 }
    }
}

/// A matrix's groups, rank and null space.
pub(super) struct NullSpace {
    pub(super) groups: ColumnGroups,
    pub(super) rank: usize,
    /// One direction for each column without a pivot, ascending.
    pub(super) directions: Vec<Direction>,
}

/// The null space of `a` over `n` columns. A number that is not finite, given
/// or reached on the way, turns the zeros of other groups into NaN in a whole
/// elimination: then all columns are one group, which is that elimination.
pub(super) fn null_space(a: &[Vec<f64>], n: usize, relative_tol: f64) -> NullSpace {
    let by_group = |groups: ColumnGroups| {
        let (rank, directions, finite) = eliminate(a, n, &groups, relative_tol);
        (NullSpace { groups, rank, directions }, finite)
    };
    match by_group(ColumnGroups::of_rows(a, n)) {
        (space, true) => space,
        _ => by_group(ColumnGroups::whole(n)).0,
    }
}

/// The rank and null space of `a`, and whether every number stayed finite.
fn eliminate(a: &[Vec<f64>], n: usize, groups: &ColumnGroups, relative_tol: f64) -> (usize, Vec<Direction>, bool) {
    let tol = tolerance(a.iter().map(Vec::as_slice), relative_tol);
    let mut rows: Vec<Vec<Row>> = groups.columns.iter().map(|_| Vec::new()).collect();
    // The group and index of the row at each place; none for a row of zeros.
    let mut at: Vec<Option<(usize, usize)>> = Vec::with_capacity(a.len());
    for (place, row) in a.iter().enumerate() {
        at.push(groups.of_row(row).map(|g| {
            rows[g].push(Row { place, values: groups.columns[g].iter().map(|&c| row[c]).collect() });
            (g, rows[g].len() - 1)
        }));
    }
    let mut rank = 0;
    // Each group's pivots, in the order found: the column's place in the group and the row.
    let mut pivots: Vec<Vec<(usize, usize)>> = groups.columns.iter().map(|_| Vec::new()).collect();
    let mut has_pivot = vec![false; n];
    for c in 0..n {
        if rank >= a.len() {
            break;
        }
        let (g, column) = groups.of[c];
        let Some((k, from)) = reduce_column(&mut rows[g], rank, column, tol) else { continue };
        if from != rank {
            let displaced = at[rank];
            if let Some((other, row)) = displaced.filter(|d| d.0 != g) {
                rows[other][row].place = from;
            }
            at[from] = displaced;
            at[rank] = Some((g, k));
        }
        pivots[g].push((column, k));
        has_pivot[c] = true;
        rank += 1;
    }
    let directions = (0..n)
        .filter(|&c| !has_pivot[c])
        .map(|c| {
            let (group, free) = groups.of[c];
            let mut values = vec![0.0; groups.columns[group].len()];
            values[free] = 1.0;
            for &(column, k) in &pivots[group] {
                values[column] = -rows[group][k].values[free];
            }
            Direction { group, values }
        })
        .collect();
    // Once not finite, a row stays so.
    let finite = rows.iter().flatten().all(|row| row.values.iter().all(|v| v.is_finite()));
    (rank, directions, finite)
}

/// The rank of the matrix of `count` rows whose rows that are not all zero are
/// `rows`, given with their places.
pub(super) fn rank_of(rows: impl Iterator<Item = (usize, Vec<f64>)>, count: usize, columns: usize, relative_tol: f64) -> usize {
    let mut rows: Vec<Row> = rows.map(|(place, values)| Row { place, values }).collect();
    let tol = tolerance(rows.iter().map(|r| r.values.as_slice()), relative_tol);
    let mut rank = 0;
    for column in 0..columns {
        if rank >= count {
            break;
        }
        rank += usize::from(reduce_column(&mut rows, rank, column, tol).is_some());
    }
    rank
}
