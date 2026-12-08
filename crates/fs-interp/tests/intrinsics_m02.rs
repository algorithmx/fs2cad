//! The M0.2 intrinsics: `@atan2`, `@exp2`, `@log10`, `@matrixSvd` and
//! `@valuesSortedById`, and the math domain errors `math.fs` documents.

// Test crate: helper functions may panic and index like the `#[test]` functions
// that `clippy.toml` exempts.
#![cfg_attr(
    test,
    allow(
        clippy::unwrap_used,
        clippy::expect_used,
        clippy::panic,
        clippy::indexing_slicing
    )
)]

mod common;

use common::{eval, eval_err, eval_in, num, std_interp, strings};
use fs_interp::{Interp, MemoryLoader, StubKernel, Value};

type Matrix = Vec<Vec<f64>>;

/// Evaluate `expr` in an otherwise empty module.
fn local(expr: &str) -> Value {
    let mut loader = MemoryLoader::default();
    loader.modules.insert("test/main.fs".into(), String::new());
    let mut i = Interp::new(Box::new(StubKernel::new()), Box::new(loader));
    let m = i.load_module("test/main.fs").unwrap();
    i.eval_in(&m, expr)
        .unwrap_or_else(|e| panic!("eval `{expr}`: {e}"))
}

fn matrix(v: Value) -> Matrix {
    v.as_array()
        .expect("array")
        .iter()
        .map(|row| {
            row.as_array()
                .expect("row")
                .iter()
                .map(|x| x.as_number().expect("number"))
                .collect()
        })
        .collect()
}

fn close(a: f64, b: f64) -> bool {
    (a - b).abs() <= 1e-12 * b.abs().max(1.0)
}

#[test]
fn atan2_quadrants() {
    // The examples in units.fs: the counterclockwise angle from `[0, 1]`.
    const PI: f64 = std::f64::consts::PI;
    for (y, x, angle) in [
        (0.0, 1.0, 0.0),
        (1.0, 0.0, PI / 2.0),
        (0.0, -1.0, PI),
        (-1.0, 0.0, -PI / 2.0),
    ] {
        assert!(
            close(num(&local(&format!("@atan2({y}, {x})"))), angle),
            "atan2({y}, {x})"
        );
    }
    // Through the std wrappers, which return an angle in radians.
    let mut i = std_interp();
    assert!(close(num(&eval(&mut i, "atan2(1, 0) / degree")), 90.0));
    assert!(close(
        num(&eval(&mut i, "atan2(1 * inch, 0 * inch) / degree")),
        90.0
    ));
}

#[test]
fn exp2_and_log10() {
    assert_eq!(num(&local("@exp2(10)")), 1024.0);
    assert_eq!(num(&local("@log10(1000)")), 3.0);
    assert_eq!(local("@log10(0)").as_number(), Some(f64::NEG_INFINITY));
    // Through the std wrappers.
    let mut i = std_interp();
    assert_eq!(num(&eval(&mut i, "exp2(10)")), 1024.0);
    assert_eq!(num(&eval(&mut i, "log10(1000)")), 3.0);
    assert_eq!(
        eval(&mut i, "log10(0)").as_number(),
        Some(f64::NEG_INFINITY)
    );
}

#[test]
fn domain_errors_throw() {
    // math.fs: `sqrt(-4)`, `log(-1)` and `log10(-1)` throw; `log(0)` is `-inf`.
    assert_eq!(num(&local("@sqrt(4)")), 2.0);
    assert_eq!(local("@log(0)").as_number(), Some(f64::NEG_INFINITY));
    for expr in ["@sqrt(-4)", "@log(-1)", "@log10(-1)"] {
        let err = eval_err(&mut local_interp(), "test/main.fs", expr);
        assert!(err.is_catchable(), "{expr}: {err}");
        assert!(err.to_string().contains("negative"), "{expr}: {err}");
    }
    // So FeatureScript's `try` catches them.
    assert_eq!(num(&local("try(@sqrt(-4)) ?? 7")), 7.0);
    let mut i = std_interp();
    assert!(eval_err(&mut i, "onshape/std/geometry.fs", "sqrt(-4)")
        .to_string()
        .contains("negative"));
}

fn local_interp() -> Interp {
    let mut loader = MemoryLoader::default();
    loader.modules.insert("test/main.fs".into(), String::new());
    Interp::new(Box::new(StubKernel::new()), Box::new(loader))
}

/// `@matrixSvd(m)` of a matrix literal, as `(u, s, v)`.
fn svd(i: &mut Interp, m: &str) -> (Matrix, Matrix, Matrix) {
    let r = eval(i, &format!("@matrixSvd({m})"));
    let part = |name: &str| matrix(r.get(&Value::from(name)).unwrap());
    (part("u"), part("s"), part("v"))
}

#[test]
fn svd_matches_the_documented_contract() {
    // matrix.fs: `m == u * s * transpose(v)`, with `u` n×n, `s` n×p diagonal
    // and `v` p×p. editCurve.fs relies on the singular values descending.
    let mut i = std_interp();
    // (matrix, rows, columns, singular values)
    let cases: &[(&str, usize, usize, Vec<f64>)] = &[
        ("[[2, 1], [1, 2]]", 2, 2, vec![3.0, 1.0]),
        (
            "[[1, 2], [3, 4]]",
            2,
            2,
            // The eigenvalues of `transpose(m) * m` are `15 ± sqrt(221)`.
            vec![(15.0 + 221f64.sqrt()).sqrt(), (15.0 - 221f64.sqrt()).sqrt()],
        ),
        ("[[1, 0], [0, 1], [1, 1]]", 3, 2, vec![3f64.sqrt(), 1.0]),
        ("[[3, -4, 0], [0, 0, 12]]", 2, 3, vec![12.0, 5.0]),
        ("[[3, -4, 0]]", 1, 3, vec![5.0]),
        ("[[3], [-4], [12]]", 3, 1, vec![13.0]),
        (
            "[[1, 2], [2, 4], [3, 6]]",
            3,
            2,
            vec![8.366600265340756, 0.0],
        ),
        ("[[0, 0], [0, 0]]", 2, 2, vec![0.0, 0.0]),
        ("[[-5]]", 1, 1, vec![5.0]),
    ];
    for (expr, n, p, sigma) in cases {
        let m = matrix(eval(&mut i, expr));
        let (u, s, v) = svd(&mut i, expr);
        let shape = |q: &Matrix| (q.len(), q.first().map_or(0, |row| row.len()));
        assert_eq!(shape(&u), (*n, *n), "{expr}: u");
        assert_eq!(shape(&s), (*n, *p), "{expr}: s");
        assert_eq!(shape(&v), (*p, *p), "{expr}: v");

        // `s` is diagonal, with the singular values descending.
        for (r, row) in s.iter().enumerate() {
            for (c, x) in row.iter().enumerate() {
                let want = if r == c {
                    sigma.get(r).copied().unwrap_or(0.0)
                } else {
                    0.0
                };
                assert!(close(*x, want), "{expr}: s[{r}][{c}] = {x}, want {want}");
            }
        }

        // `u` and `v` are unitary: their columns are orthonormal.
        for (q, dim) in [(&u, *n), (&v, *p)] {
            for a in 0..dim {
                for b in 0..dim {
                    let dot: f64 = (0..dim).map(|k| q[k][a] * q[k][b]).sum();
                    let want = if a == b { 1.0 } else { 0.0 };
                    assert!((dot - want).abs() <= 1e-12, "{expr}: columns {a} and {b}");
                }
            }
        }

        // And `m == u * s * transpose(v)`.
        for a in 0..*n {
            for b in 0..*p {
                let got: f64 = sigma
                    .iter()
                    .enumerate()
                    .map(|(k, x)| u[a][k] * x * v[b][k])
                    .sum();
                assert!(
                    (got - m[a][b]).abs() <= 1e-12 * sigma[0].max(1.0),
                    "{expr}: m[{a}][{b}] = {}, want {}",
                    got,
                    m[a][b]
                );
            }
        }
    }
}

#[test]
fn svd_of_a_symmetric_two_by_two_reads_as_eigenvectors() {
    // editCurve.fs takes row 1 of `u` as the normal of a best-fit plane over
    // a symmetric 2x2 matrix. That row is the eigenvector of the smallest
    // eigenvalue exactly when `u` is symmetric.
    let mut i = std_interp();
    for (m, normal) in [
        ("[[2, 1], [1, 2]]", (1.0, -1.0)),
        ("[[2, -1], [-1, 2]]", (1.0, 1.0)),
    ] {
        let (u, _, _) = svd(&mut i, m);
        assert!(
            (u[0][1] - u[1][0]).abs() <= 1e-12,
            "{m}: u is not symmetric: {u:?}"
        );
        let (a, b) = (u[1][0], u[1][1]);
        assert!(
            (a * normal.1 - b * normal.0).abs() <= 1e-12,
            "{m}: row 1 is ({a}, {b})"
        );
        // The std wrapper hands back matrices.
        for part in ["u", "s", "v"] {
            assert!(
                eval(&mut i, &format!("svd(matrix({m})).{part} is Matrix"))
                    .as_bool()
                    .unwrap(),
                "{m}: {part}"
            );
        }
    }
}

#[test]
fn values_sorted_by_id_follows_the_order_features_were_started() {
    // Started: `["b"]`, then `["a"]`, then `["b", "child"]`; `["z"]` never.
    // So values come in start order, not key order, never-started ids last.
    let v = local(
        "(() => {
            const context = @newContext();
            @startFeature(context, [\"b\"], {});
            @startFeature(context, [\"a\"], {});
            @startFeature(context, [\"b\", \"child\"], {});
            return @valuesSortedById(context, { ([\"z\"]) : \"Z\", ([\"b\", \"child\"]) : \"C\", ([\"a\"]) : \"A\", ([\"b\"]) : \"B\" });
        })()",
    );
    assert_eq!(strings(&v), ["B", "A", "C", "Z"]);
}

#[test]
fn std_values_sorted_by_id() {
    // featureList.fs: "the order that the subfeatures were started". An Id
    // from `makeId` carries the `Id` tag, which the lookup ignores.
    let mut i = std_interp();
    let v = eval_in(
        &mut i,
        "onshape/std/featureList.fs",
        "(() => {
            const context = newContext();
            @startFeature(context, makeId(\"second\"), {});
            @startFeature(context, makeId(\"first\"), {});
            return valuesSortedById(context, { (makeId(\"first\")) : \"F\", (makeId(\"second\")) : \"S\", (makeId(\"other\")) : \"O\" });
        })()",
    );
    assert_eq!(strings(&v), ["S", "F", "O"]);
}
