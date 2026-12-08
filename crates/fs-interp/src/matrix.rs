//! `@matrix*` intrinsics. A FeatureScript matrix is an array of equal-length
//! rows of numbers; a vector is a flat array of numbers.

#![allow(clippy::needless_range_loop)]

use crate::error::{Error, EvalResult};
use crate::num::trunc_usize;
use crate::value::{Map, Value};
use std::cmp::Ordering;

type M = Vec<Vec<f64>>;

pub fn call(name: &str, args: &[Value]) -> Option<EvalResult<Value>> {
    let r = match name {
        "@isMatrix" => Ok(Value::Bool(
            args.first().is_some_and(|v| to_matrix(v).is_ok()),
        )),
        "@matrixIdentity" => (|| {
            let n = trunc_usize(arg_num(args, 0)?);
            Ok(from_matrix(
                (0..n)
                    .map(|i| (0..n).map(|j| if i == j { 1.0 } else { 0.0 }).collect())
                    .collect(),
            ))
        })(),
        "@matrixSum" => elementwise(args, |a, b| a + b),
        "@matrixDifference" => elementwise(args, |a, b| a - b),
        "@matrixCwiseProduct" => elementwise(args, |a, b| a * b),
        "@matrixNegate" => arg_matrix(args, 0)
            .map(|m| from_matrix(m.iter().map(|r| r.iter().map(|x| -x).collect()).collect())),
        "@matrixTranspose" => arg_matrix(args, 0).and_then(|m| transpose(&m).map(from_matrix)),
        "@matrixMultiply" => multiply(args),
        "@matrixSquaredNorm" => {
            arg_matrix(args, 0).map(|m| Value::Number(m.iter().flatten().map(|x| x * x).sum()))
        }
        "@matrixDeterminant" => {
            arg_matrix(args, 0).and_then(|m| determinant(&m).map(Value::Number))
        }
        "@matrixInverse" => arg_matrix(args, 0).and_then(|m| inverse(&m).map(from_matrix)),
        "@matrixSvd" => arg_matrix(args, 0).and_then(|m| {
            let (u, s, v) = svd(&m)?;
            let mut out = Map::new();
            out.insert(Value::from("u"), from_matrix(u));
            out.insert(Value::from("s"), from_matrix(s));
            out.insert(Value::from("v"), from_matrix(v));
            Ok(Value::map(out))
        }),
        "@matrixRotation3d" => rotation3d(args),
        _ => return None,
    };
    Some(r)
}

fn arg_num(args: &[Value], i: usize) -> EvalResult<f64> {
    args.get(i).and_then(|v| v.as_number()).ok_or_else(|| {
        Error::type_error(format!("argument {} must be a number", i.saturating_add(1)))
    })
}

fn to_vector(v: &Value) -> EvalResult<Vec<f64>> {
    let a = v
        .as_array()
        .ok_or_else(|| Error::type_error("expected a numeric array"))?;
    a.iter()
        .map(|x| {
            x.as_number()
                .ok_or_else(|| Error::type_error("expected a numeric array"))
        })
        .collect()
}

fn to_matrix(v: &Value) -> EvalResult<M> {
    let rows = v
        .as_array()
        .ok_or_else(|| Error::type_error("expected a matrix (array of rows)"))?;
    let m: M = rows.iter().map(to_vector).collect::<EvalResult<_>>()?;
    if let Some(first) = m.first() {
        if m.iter().any(|r| r.len() != first.len()) {
            return Err(Error::type_error(
                "matrix rows must all have the same length",
            ));
        }
    }
    Ok(m)
}

fn arg_matrix(args: &[Value], i: usize) -> EvalResult<M> {
    to_matrix(
        args.get(i)
            .ok_or_else(|| Error::runtime("missing matrix argument"))?,
    )
}

fn from_vector(v: Vec<f64>) -> Value {
    Value::array(v.into_iter().map(Value::Number).collect())
}

fn from_matrix(m: M) -> Value {
    Value::array(m.into_iter().map(from_vector).collect())
}

// Every access below goes through `row_at`, `at` and `put`. The matrices are
// rectangular by construction, so their error reports a shape bug rather than
// bad input.

fn out_of_range() -> Error {
    Error::runtime("matrix entry out of range")
}

/// An entry of a matrix row.
fn row_at(row: &[f64], j: usize) -> EvalResult<f64> {
    row.get(j).copied().ok_or_else(out_of_range)
}

/// An entry of `m`.
fn at(m: &M, i: usize, j: usize) -> EvalResult<f64> {
    m.get(i)
        .ok_or_else(out_of_range)
        .and_then(|row| row_at(row, j))
}

/// Sets an entry of `m`.
fn put(m: &mut M, i: usize, j: usize, value: f64) -> EvalResult<()> {
    m.get_mut(i)
        .and_then(|row| row.get_mut(j))
        .map(|slot| *slot = value)
        .ok_or_else(out_of_range)
}

/// Column `j` of `m`.
fn column(m: &M, j: usize) -> EvalResult<Vec<f64>> {
    m.iter().map(|r| row_at(r, j)).collect()
}

fn transpose(m: &M) -> EvalResult<M> {
    let Some(first) = m.first() else {
        return Ok(Vec::new());
    };
    (0..first.len())
        .map(|j| m.iter().map(|r| row_at(r, j)).collect())
        .collect()
}

fn elementwise(args: &[Value], f: fn(f64, f64) -> f64) -> EvalResult<Value> {
    let a = arg_matrix(args, 0)?;
    let b = arg_matrix(args, 1)?;
    if a.len() != b.len() || a.first().map(|r| r.len()) != b.first().map(|r| r.len()) {
        return Err(Error::runtime("matrix sizes do not match"));
    }
    Ok(from_matrix(
        a.iter()
            .zip(&b)
            .map(|(ra, rb)| ra.iter().zip(rb).map(|(x, y)| f(*x, *y)).collect())
            .collect(),
    ))
}

/// `@matrixMultiply` accepts matrix×matrix, matrix×vector, matrix×scalar and
/// scalar×matrix.
fn multiply(args: &[Value]) -> EvalResult<Value> {
    let a = args
        .first()
        .ok_or_else(|| Error::runtime("missing argument"))?;
    let b = args
        .get(1)
        .ok_or_else(|| Error::runtime("missing argument"))?;
    if let Some(s) = a.as_number() {
        let m = to_matrix(b)?;
        return Ok(from_matrix(
            m.iter()
                .map(|r| r.iter().map(|x| x * s).collect())
                .collect(),
        ));
    }
    let m = to_matrix(a)?;
    if let Some(s) = b.as_number() {
        return Ok(from_matrix(
            m.iter()
                .map(|r| r.iter().map(|x| x * s).collect())
                .collect(),
        ));
    }
    // Vector (flat) or matrix (nested)?
    let is_vector = b
        .as_array()
        .is_some_and(|arr| arr.first().is_some_and(|x| x.as_number().is_some()));
    if is_vector {
        let v = to_vector(b)?;
        if m.first().is_some_and(|r| r.len() != v.len()) {
            return Err(Error::runtime("matrix/vector size mismatch"));
        }
        return Ok(from_vector(
            m.iter()
                .map(|r| r.iter().zip(&v).map(|(x, y)| x * y).sum())
                .collect(),
        ));
    }
    let n = to_matrix(b)?;
    let inner = m.first().map(|r| r.len()).unwrap_or(0);
    if inner != n.len() {
        return Err(Error::runtime("matrix size mismatch"));
    }
    let cols = n.first().map(|r| r.len()).unwrap_or(0);
    let mut out = Vec::with_capacity(m.len());
    for r in &m {
        let mut row = Vec::with_capacity(cols);
        for j in 0..cols {
            // Summed in the same order as `Iterator::sum`.
            let mut sum = 0.0;
            for k in 0..inner {
                let (x, y) = (row_at(r, k)?, at(&n, k, j)?);
                sum += x * y;
            }
            row.push(sum);
        }
        out.push(row);
    }
    Ok(from_matrix(out))
}

/// The row, from row `i` on, whose column `i` entry has the largest magnitude.
/// Of equal candidates the last wins, like `Iterator::max_by`; a NaN compares
/// to nothing and is passed over.
fn pivot(a: &M, i: usize, n: usize) -> EvalResult<usize> {
    let mut p = i;
    for x in i..n {
        let (candidate, current) = (at(a, x, i)?.abs(), at(a, p, i)?.abs());
        if candidate
            .partial_cmp(&current)
            .is_some_and(|o| o != Ordering::Less)
        {
            p = x;
        }
    }
    Ok(p)
}

fn determinant(m: &M) -> EvalResult<f64> {
    let n = m.len();
    if m.iter().any(|r| r.len() != n) {
        return Err(Error::runtime("determinant requires a square matrix"));
    }
    // LU with partial pivoting.
    let mut a = m.clone();
    let mut det = 1.0;
    for i in 0..n {
        let p = pivot(&a, i, n)?;
        if at(&a, p, i)? == 0.0 {
            return Ok(0.0);
        }
        if p != i {
            a.swap(p, i);
            det = -det;
        }
        det *= at(&a, i, i)?;
        for r in i.saturating_add(1)..n {
            let f = at(&a, r, i)? / at(&a, i, i)?;
            for c in i..n {
                let updated = at(&a, r, c)? - f * at(&a, i, c)?;
                put(&mut a, r, c, updated)?;
            }
        }
    }
    Ok(det)
}

/// Gauss-Jordan inverse; singular matrices yield infinities/NaNs, matching
/// the documented FeatureScript behaviour.
fn inverse(m: &M) -> EvalResult<M> {
    let n = m.len();
    if m.iter().any(|r| r.len() != n) {
        return Err(Error::runtime("inverse requires a square matrix"));
    }
    let mut a: M = m
        .iter()
        .enumerate()
        .map(|(i, r)| {
            let mut row = r.clone();
            row.extend((0..n).map(|j| if i == j { 1.0 } else { 0.0 }));
            row
        })
        .collect();
    let width = n.saturating_mul(2);
    for i in 0..n {
        let p = pivot(&a, i, n)?;
        a.swap(p, i);
        let pivot = at(&a, i, i)?;
        for c in 0..width {
            let scaled = at(&a, i, c)? / pivot;
            put(&mut a, i, c, scaled)?;
        }
        for r in 0..n {
            if r != i {
                let f = at(&a, r, i)?;
                for c in 0..width {
                    let updated = at(&a, r, c)? - f * at(&a, i, c)?;
                    put(&mut a, r, c, updated)?;
                }
            }
        }
    }
    Ok(a.into_iter()
        .map(|r| r.get(n..).map(<[f64]>::to_vec).unwrap_or_default())
        .collect())
}

/// `@matrixRotation3d(axis, angleRadians)` — Rodrigues' rotation matrix.
fn rotation3d(args: &[Value]) -> EvalResult<Value> {
    let axis = to_vector(args.first().ok_or_else(|| Error::runtime("missing axis"))?)?;
    let angle = arg_num(args, 1)?;
    let [x, y, z] = axis.as_slice() else {
        return Err(Error::runtime("rotation axis must have 3 components"));
    };
    let len = axis.iter().map(|x| x * x).sum::<f64>().sqrt();
    if len == 0.0 {
        return Err(Error::runtime("rotation axis must be non-zero"));
    }
    let (x, y, z) = (x / len, y / len, z / len);
    let (s, c) = angle.sin_cos();
    let t = 1.0 - c;
    Ok(from_matrix(vec![
        vec![t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        vec![t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        vec![t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]))
}

// ---------------------------------------------------------------------------
// Singular value decomposition
// ---------------------------------------------------------------------------

/// Jacobi sweeps before giving up; a few usually suffice.
const SVD_SWEEPS: usize = 60;
/// Columns whose inner product is this small relative to their norms are
/// treated as orthogonal.
const SVD_ORTHOGONAL: f64 = 1e-15;
/// A singular value this small relative to the largest one has no usable
/// singular vector and is completed instead.
const SVD_ZERO: f64 = 1e-14;

type Columns = Vec<Vec<f64>>;
/// Columns of singular vectors, `None` where there is none yet.
type MaybeColumns = Vec<Option<Vec<f64>>>;

fn identity(n: usize) -> M {
    (0..n)
        .map(|i| (0..n).map(|j| if i == j { 1.0 } else { 0.0 }).collect())
        .collect()
}

fn column_norm(m: &M, j: usize) -> EvalResult<f64> {
    let col = column(m, j)?;
    Ok(col.iter().map(|x| x * x).sum::<f64>().sqrt())
}

fn dot(a: &[f64], b: &[f64]) -> f64 {
    a.iter().zip(b).map(|(x, y)| x * y).sum()
}

/// Whether `m`, which must be square, equals its transpose.
fn is_symmetric(m: &M) -> EvalResult<bool> {
    let n = m.len();
    for i in 0..n {
        for j in 0..n {
            if at(m, i, j)? != at(m, j, i)? {
                return Ok(false);
            }
        }
    }
    Ok(true)
}

/// The diagonal entries of the two columns of a 2×2 pair; `None` where a
/// column is missing.
fn diagonal2(cols: &MaybeColumns) -> Option<(f64, f64)> {
    Some((
        cols.first()?.as_ref()?.first().copied()?,
        cols.get(1)?.as_ref()?.get(1).copied()?,
    ))
}

/// Negates column `i` of `cols`, if it has one.
fn negate_column(cols: &mut MaybeColumns, i: usize) {
    if let Some(col) = cols.get_mut(i).and_then(|c| c.as_mut()) {
        col.iter_mut().for_each(|x| *x = -*x);
    }
}

/// `@matrixSvd(m)`: `m == u * s * transpose(v)` with `u` n×n, `s` n×p diagonal
/// and `v` p×p for an n×p `m` (`matrix.fs`). Singular values descend, the
/// smallest last, which is the order the std relies on (`editCurve.fs`).
///
/// A pair of singular vectors is determined only up to a shared sign. Signs
/// are fixed so that the largest-magnitude entry of each column of `u` is
/// positive. For a square symmetric `m`, `u` further equals `v` up to sign
/// (its left and right singular vectors are the same), and for 2×2 `u` is made
/// symmetric: `editCurve.fs` takes row 1 of `u` for such a matrix and wants
/// the eigenvector of its smallest eigenvalue, which is then column 1 too.
fn svd(m: &M) -> EvalResult<(M, M, M)> {
    let n = m.len();
    let p = m.first().map_or(0, |r| r.len());
    // Work on the transpose when there are more columns than rows, so that
    // the columns to orthogonalise are the short ones.
    let flipped = p > n;
    let (rows, cols) = if flipped { (p, n) } else { (n, p) };
    let entry = |i: usize, j: usize| if flipped { at(m, j, i) } else { at(m, i, j) };
    let mut b: M = (0..rows)
        .map(|i| (0..cols).map(|j| entry(i, j)).collect())
        .collect::<EvalResult<M>>()?;
    // `v` accumulates the rotations, so that `b == (m or mᵀ) * v`.
    let mut v: M = identity(cols);

    // One-sided Jacobi: rotate column pairs of `b` until they are all orthogonal.
    for _ in 0..SVD_SWEEPS {
        let mut rotated = false;
        for second in 1..cols {
            for first in 0..second {
                let (mut alpha, mut beta, mut gamma) = (0.0, 0.0, 0.0);
                for i in 0..rows {
                    let (x, y) = (at(&b, i, first)?, at(&b, i, second)?);
                    alpha += x * x;
                    beta += y * y;
                    gamma += x * y;
                }
                // Already orthogonal. (A NaN is never greater, so it never rotates.)
                if gamma
                    .abs()
                    .partial_cmp(&(SVD_ORTHOGONAL * (alpha * beta).sqrt()))
                    != Some(Ordering::Greater)
                {
                    continue;
                }
                let zeta = (beta - alpha) / (2.0 * gamma);
                let t = zeta.signum() / (zeta.abs() + (1.0 + zeta * zeta).sqrt());
                let c = 1.0 / (1.0 + t * t).sqrt();
                let s = c * t;
                if s == 0.0 {
                    continue;
                }
                rotated = true;
                for i in 0..rows {
                    let (x, y) = (at(&b, i, first)?, at(&b, i, second)?);
                    put(&mut b, i, first, c * x - s * y)?;
                    put(&mut b, i, second, s * x + c * y)?;
                }
                for i in 0..cols {
                    let (x, y) = (at(&v, i, first)?, at(&v, i, second)?);
                    put(&mut v, i, first, c * x - s * y)?;
                    put(&mut v, i, second, s * x + c * y)?;
                }
            }
        }
        if !rotated {
            break;
        }
    }

    // Singular values, largest first. Column `j` of `b` is its singular value
    // times a left singular vector of `m` (a right one if `flipped`).
    let mut order: Vec<(f64, usize)> = (0..cols)
        .map(|j| column_norm(&b, j).map(|s| (s, j)))
        .collect::<EvalResult<_>>()?;
    order.sort_by(|a, b| b.0.total_cmp(&a.0).then(a.1.cmp(&b.1)));
    let largest = order.first().map_or(0.0, |(s, _)| *s);
    let mut sigma = Vec::with_capacity(cols);
    let mut thin: Vec<Option<Vec<f64>>> = Vec::with_capacity(cols);
    let mut turned: Columns = Vec::with_capacity(cols);
    for (s, j) in order {
        sigma.push(s);
        let vector = (0..rows)
            .map(|i| at(&b, i, j).map(|x| x / s))
            .collect::<EvalResult<Vec<f64>>>();
        thin.push((s > largest * SVD_ZERO).then_some(vector).transpose()?);
        turned.push(column(&v, j)?);
    }
    // Left and right singular vectors as columns, `None` where there is none.
    let (mut left, mut right): (MaybeColumns, MaybeColumns) = if flipped {
        (turned.into_iter().map(Some).collect(), thin)
    } else {
        (thin, turned.into_iter().map(Some).collect())
    };

    let symmetric = n == p && is_symmetric(m)?;
    if symmetric {
        // A symmetric matrix has the same left and right singular vectors.
        for (l, r) in left.iter_mut().zip(right.iter()) {
            let sign = l
                .as_ref()
                .and_then(|l| r.as_ref().map(|r| dot(l, r).signum()))
                .unwrap_or(1.0);
            *l = r.as_ref().map(|r| r.iter().map(|x| sign * x).collect());
        }
    }
    for (l, r) in left.iter_mut().zip(right.iter_mut()) {
        match (l.as_mut(), r.as_mut()) {
            (Some(l), Some(r)) => make_lead_positive(l, Some(r)),
            (Some(l), None) => make_lead_positive(l, None),
            (None, Some(r)) => make_lead_positive(r, None),
            (None, None) => {}
        }
    }
    if symmetric && n == 2 {
        // Of the sign choices, take the one with the smaller |trace|: for a
        // symmetric 2×2 that is the one with a symmetric `u`. A zero singular
        // value leaves a column missing; `finish` completes it as it is.
        if let Some((u00, u11)) = diagonal2(&left) {
            if (u00 + u11).abs() > (u00 - u11).abs() {
                negate_column(&mut left, 1);
                negate_column(&mut right, 1);
            }
        }
    }

    let finish = |cols: Vec<Option<Vec<f64>>>, dim| -> EvalResult<M> {
        // Missing vectors (zero singular values) come last, so dropping them
        // and completing keeps each vector with its singular value.
        let mut cols: Columns = cols.into_iter().flatten().collect();
        complete_orthonormal(&mut cols, dim, dim);
        (0..dim)
            .map(|r| {
                cols.iter()
                    .map(|c| c.get(r).copied().ok_or_else(out_of_range))
                    .collect()
            })
            .collect()
    };
    let u = finish(left, n)?;
    let v = finish(right, p)?;
    let s = (0..n)
        .map(|i| {
            (0..p)
                .map(|j| {
                    if i == j {
                        sigma.get(i).copied().unwrap_or(0.0)
                    } else {
                        0.0
                    }
                })
                .collect()
        })
        .collect();
    Ok((u, s, v))
}

/// Flip the signs of `a` (and of its partner `b`, given) so that the first
/// largest-magnitude entry of `a` is positive.
fn make_lead_positive(a: &mut [f64], b: Option<&mut [f64]>) {
    if a.is_empty() {
        return;
    }
    // The first entry of the largest magnitude: a later one wins only if it
    // is strictly larger.
    let lead = a.iter().enumerate().skip(1).fold(0usize, |lead, (i, x)| {
        let larger = a.get(lead).is_some_and(|current| x.abs() > current.abs());
        if larger {
            i
        } else {
            lead
        }
    });
    if a.get(lead).is_some_and(|x| *x < 0.0) {
        a.iter_mut().for_each(|x| *x = -*x);
        if let Some(b) = b {
            b.iter_mut().for_each(|x| *x = -*x);
        }
    }
}

/// Extend `cols` — orthonormal vectors of length `dim` — to `count` vectors,
/// at each step taking the canonical basis vector most orthogonal to those
/// already there.
fn complete_orthonormal(cols: &mut Columns, dim: usize, count: usize) {
    while cols.len() < count {
        let (mut best_norm, mut best) = (0.0, vec![0.0; dim]);
        for j in 0..dim {
            let mut cand = vec![0.0; dim];
            if let Some(unit) = cand.get_mut(j) {
                *unit = 1.0;
            }
            // Projected out twice: once is not always enough.
            for _ in 0..2 {
                for c in cols.iter() {
                    let d = dot(c, &cand);
                    for (x, projected) in cand.iter_mut().zip(c) {
                        *x -= d * projected;
                    }
                }
            }
            let norm = cand.iter().map(|x| x * x).sum::<f64>().sqrt();
            if norm > best_norm {
                best_norm = norm;
                best = cand;
            }
        }
        if best_norm > 0.0 {
            best.iter_mut().for_each(|x| *x /= best_norm);
        }
        cols.push(best);
    }
}
