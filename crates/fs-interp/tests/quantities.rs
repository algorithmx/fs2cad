//! Ordering quantities: `<` and its kin on two `ValueWithUnits` of one kind,
//! which the standard library's `min` and `max` need.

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

use common::{eval, eval_err, std_interp};
use fs_interp::{Interp, MemoryLoader, StubKernel};

const METERS: &str = "{ \"value\" : 2, \"unit\" : { \"meter\" : 1 } }";
const INCHES: &str = "{ \"value\" : 2, \"unit\" : { \"inch\" : 1 } }";
const SECONDS: &str = "{ \"value\" : 2, \"unit\" : { \"second\" : 1 } }";
const SQUARE_METERS: &str = "{ \"value\" : 2, \"unit\" : { \"meter\" : 2 } }";
const NEGATIVE_METERS: &str = "{ \"value\" : -2, \"unit\" : { \"meter\" : 1 } }";

/// Evaluate `expr` with no standard library behind it.
fn plain(expr: &str) -> Result<bool, String> {
    let mut loader = MemoryLoader::default();
    loader.modules.insert("test/main.fs".into(), String::new());
    let mut interp = Interp::new(Box::new(StubKernel::new()), Box::new(loader));
    let module = interp.load_module("test/main.fs").unwrap();
    match interp.eval_in(&module, expr) {
        Ok(value) => value
            .as_bool()
            .ok_or_else(|| format!("not a boolean: {value}")),
        Err(error) => Err(error.to_string()),
    }
}

const ONE_METER: &str = "{ \"value\" : 1, \"unit\" : { \"meter\" : 1 } }";

#[test]
fn quantities_of_one_kind_are_ordered_by_their_values() {
    for (expr, expected) in [
        (format!("{ONE_METER} < {METERS}"), "true"),
        (format!("{METERS} <= {ONE_METER}"), "false"),
        (format!("{METERS} > {ONE_METER}"), "true"),
        (format!("{ONE_METER} >= {METERS}"), "false"),
        (format!("{METERS} <= {METERS}"), "true"),
        // Unit names are compared as they stand: an inch is not a meter.
        (format!("{METERS} < {INCHES}"), "error"),
        // Nor is a length an area, or a time.
        (format!("{METERS} < {SQUARE_METERS}"), "error"),
        (format!("{METERS} < {SECONDS}"), "error"),
        // A quantity is not compared with a bare number.
        (format!("{METERS} < 3"), "error"),
    ] {
        let got = match plain(&expr) {
            Ok(true) => "true",
            Ok(false) => "false",
            Err(_) => "error",
        };
        assert_eq!(got, expected, "{expr}");
    }
    // A quantity stands against zero whatever its unit, and against no other
    // plain number.
    for (expr, expected) in [
        (format!("{METERS} > 0"), "true"),
        (format!("0 < {METERS}"), "true"),
        (format!("{NEGATIVE_METERS} < 0"), "true"),
        (format!("0 >= {SECONDS}"), "false"),
        (format!("{METERS} < 3"), "error"),
    ] {
        let got = match plain(&expr) {
            Ok(true) => "true",
            Ok(false) => "false",
            Err(_) => "error",
        };
        assert_eq!(got, expected, "{expr}");
    }
    // The error is the usual one for an operator nobody defines.
    assert!(plain(&format!("{METERS} < {SECONDS}"))
        .unwrap_err()
        .contains("`<` is not defined for map and map"));
}

#[test]
fn the_standard_library_min_and_max_order_lengths() {
    let mut interp = std_interp();
    // As `math.fs` documents them.
    let metres = |value: &fs_interp::Value| {
        value
            .get(&fs_interp::Value::from("value"))
            .and_then(|v| v.as_number())
            .expect("a value in metres")
    };
    let lesser = metres(&eval(&mut interp, "min(1 * meter, 1 * inch)"));
    assert!((lesser - 0.0254).abs() < 1e-15, "{lesser}");
    let greater = metres(&eval(&mut interp, "max(1 * meter, 1 * inch)"));
    assert_eq!(greater, 1.0);
    // In any unit the quantities were written in, and by all four orderings.
    // (`<` is exact: `10 * millimeter < 1 * centimeter` is decided by the
    // last bit of two products, which is not a thing to test.)
    for expr in [
        "10 * millimeter < 2 * centimeter",
        "1 * centimeter <= 30 * millimeter",
        "3 * degree > 2 * degree",
        "2 * radian >= 100 * degree",
        "min(3 * centimeter, 20 * millimeter) == 20 * millimeter",
        "max(3 * centimeter, 20 * millimeter) == 3 * centimeter",
        // `abs` is `value < 0 ? -value : value`, against a plain zero.
        "abs(-30 * millimeter) == 30 * millimeter",
        "abs(30 * millimeter) == 30 * millimeter",
        "-(5 * centimeter) == -50 * millimeter",
    ] {
        assert_eq!(eval(&mut interp, expr).as_bool(), Some(true), "{expr}");
    }
}

#[test]
fn a_vector_of_quantities_normalizes_to_unitless_numbers() {
    let mut interp = std_interp();
    // As `vector.fs` documents: the result of normalizing is unitless.
    let unitless = eval(&mut interp, "normalize(vector(3, 4, 0) * meter)");
    let numbers: Vec<Option<f64>> = unitless
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.as_number())
        .collect();
    assert_eq!(numbers.len(), 3);
    assert!((numbers[0].unwrap() - 0.6).abs() < 1e-12);
    assert!((numbers[1].unwrap() - 0.8).abs() < 1e-12);
    assert!(numbers[2].unwrap().abs() < 1e-12);
    // A direction at that: what `fCylinder` takes from its two centres.
    let direction = eval(
        &mut interp,
        "normalize(vector(0, 0, 50) * millimeter - vector(0, 0, 0) * meter)",
    );
    assert_eq!(direction.as_array().unwrap().len(), 3);
    assert_eq!(direction.as_array().unwrap()[2].as_number(), Some(1.0));
    assert_eq!(
        eval(&mut interp, "normalize(vector(3, 4, 0))")
            .as_array()
            .unwrap()[0]
            .as_number(),
        Some(0.6)
    );
    // Still errors where there is nothing to normalize.
    assert!(eval_err(
        &mut interp,
        "onshape/std/geometry.fs",
        "normalize(vector(0, 0, 0) * meter)"
    )
    .to_string()
    .contains("zero-length"));
}
