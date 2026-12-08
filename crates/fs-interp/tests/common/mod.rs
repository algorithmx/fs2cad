//! Shared by the integration tests that run the real standard library.

#![allow(dead_code)]

use fs_interp::{Error, Interp, Value};
use std::path::PathBuf;

/// A checkout of `onshape-std-library-mirror`. Tests that need it fail, rather
/// than pass vacuously, when there is none.
pub fn std_dir() -> PathBuf {
    if let Ok(p) = std::env::var("FS_STD_CORPUS") {
        return PathBuf::from(p);
    }
    let here = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    [
        "../../../feature_script_std",
        "../../../onshape-std-library-mirror",
    ]
    .iter()
    .map(|c| here.join(c))
    .find(|c| c.is_dir())
    .unwrap_or_else(|| {
        panic!("standard library not found next to the workspace; set FS_STD_CORPUS")
    })
}

pub fn std_interp() -> Interp {
    Interp::with_std_dir(std_dir())
}

/// Evaluate `expr` in the top-level scope of `onshape/std/geometry.fs`.
pub fn eval(interp: &mut Interp, expr: &str) -> Value {
    eval_in(interp, "onshape/std/geometry.fs", expr)
}

/// Evaluate `expr` in the top-level scope of a std module.
pub fn eval_in(interp: &mut Interp, module: &str, expr: &str) -> Value {
    let m = interp
        .load_module(module)
        .unwrap_or_else(|e| panic!("load {module}: {e}"));
    interp
        .eval_in(&m, expr)
        .unwrap_or_else(|e| panic!("eval `{expr}`: {e}"))
}

/// The error of evaluating `expr` in `module`'s top-level scope.
pub fn eval_err(interp: &mut Interp, module: &str, expr: &str) -> Error {
    let m = interp.load_module(module).unwrap();
    interp.eval_in(&m, expr).expect_err("expected an error")
}

pub fn num(v: &Value) -> f64 {
    v.as_number()
        .unwrap_or_else(|| panic!("not a number: {v:?}"))
}

pub fn flags(v: &Value) -> Vec<bool> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|b| b.as_bool().expect("boolean"))
        .collect()
}

pub fn strings(v: &Value) -> Vec<String> {
    v.as_array()
        .expect("array")
        .iter()
        .map(|s| s.to_fs_string())
        .collect()
}
