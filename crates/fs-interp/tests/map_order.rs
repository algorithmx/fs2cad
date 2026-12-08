//! Maps iterate in key order, under the total order on FeatureScript values
//! (Onshape, "Equality and ordering"), not in insertion order.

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

use common::{eval_in, num, std_dir, std_interp, strings};
use fs_interp::{DirLoader, Interp, MemoryLoader, StubKernel, Value};

/// An interpreter whose module `test/main.fs` can use the standard library.
fn interp(src: &str) -> Interp {
    let mut loader = MemoryLoader::default();
    loader.modules.insert(
        "test/main.fs".into(),
        format!(
            "import(path : \"onshape/std/string.fs\", version : \"\");\n\
             import(path : \"onshape/std/containers.fs\", version : \"\");\n{src}"
        ),
    );
    loader.fallback = Some(Box::new(DirLoader { root: std_dir() }));
    Interp::new(Box::new(StubKernel::new()), Box::new(loader))
}

/// Evaluate `expr` in an in-memory module.
fn eval(i: &mut Interp, expr: &str) -> Value {
    eval_in(i, "test/main.fs", expr)
}

/// `expr` evaluated to its array items.
fn items(i: &mut Interp, expr: &str) -> Vec<Value> {
    eval(i, expr).as_array().expect("array").to_vec()
}

/// The string items of an array literal, as comparable values.
fn strs(items: &[&str]) -> Vec<Value> {
    items.iter().map(|s| Value::from(*s)).collect()
}

#[test]
fn std_keys_values_and_first_follow_key_order() {
    let mut i = std_interp();
    // containers.fs: "the keys in the supplied map in map iteration order",
    // e.g. `keys({ "a" : 1, "c" : 2, "b" : 3 })`.
    let m = "onshape/std/containers.fs";
    assert_eq!(
        strings(&eval_in(
            &mut i,
            m,
            "keys({ \"a\" : 1, \"c\" : 2, \"b\" : 3 })"
        )),
        ["a", "b", "c"]
    );
    let values = eval_in(&mut i, m, "values({ \"a\" : 1, \"c\" : 2, \"b\" : 3 })");
    assert_eq!(
        values
            .as_array()
            .unwrap()
            .iter()
            .map(num)
            .collect::<Vec<_>>(),
        [1.0, 3.0, 2.0]
    );
    assert_eq!(
        num(&eval_in(&mut i, m, "first({ \"b\" : 1, \"a\" : 2 })")),
        2.0
    );
    // `for .. in` sees the same order.
    let collected = eval_in(
        &mut i,
        m,
        "(() => {
            var out = [];
            for (var k, v in { \"b\" : 1, \"a\" : 2, \"c\" : 3 })
                out = append(out, k ~ \":\" ~ v);
            return out;
        })()",
    );
    assert_eq!(strings(&collected), ["a:2", "b:1", "c:3"]);
}

#[test]
fn values_sort_by_type_then_value() {
    let mut i = interp("export enum E { B, A }\n");
    // undefined < boolean < number < string < ...
    assert_eq!(
        items(&mut i, "@keys({ \"s\" : 1, (2) : 2, (true) : 3, (1) : 4 })"),
        [true.into(), 1.0.into(), 2.0.into(), "s".into()]
    );
    assert_eq!(
        items(
            &mut i,
            "@keys({ (false) : 1, (true) : 2, \"ab\" : 4, \"aa\" : 5, (-1) : 6, (0) : 7 })"
        ),
        [
            false.into(),
            true.into(),
            (-1.0).into(),
            0.0.into(),
            "aa".into(),
            "ab".into()
        ]
    );
    // Enum members in declaration order.
    assert_eq!(
        strings(&eval(&mut i, "@keys({ E.A : 1, E.B : 2 })")),
        ["B", "A"]
    );
    // Arrays by length, then by their first unequal element.
    let array = |items: &[&str]| Value::array(strs(items));
    assert_eq!(
        items(
            &mut i,
            "@keys({ ([\"a\", \"x\"]) : 1, ([\"b\"]) : 2, ([\"a\"]) : 3 })"
        ),
        [array(&["a"]), array(&["b"]), array(&["a", "x"])]
    );
}

#[test]
fn assignment_and_merging_keep_key_order() {
    let mut i = interp("");
    // Assigning a new key inserts it in order; reassigning keeps its place.
    assert_eq!(
        eval(
            &mut i,
            "(() => {
                var m = { \"b\" : 1 };
                m.a = 2;
                m[\"c\"] = 3;
                m.a = 9;
                return append(@keys(m), \"\" ~ m.a);
            })()"
        )
        .as_array()
        .unwrap()
        .iter()
        .map(|v| v.to_fs_string())
        .collect::<Vec<_>>(),
        ["a", "b", "c", "9"]
    );
    // Assigning `undefined` removes the key.
    assert_eq!(
        strings(&eval(
            &mut i,
            "(() => {
                var m = { \"b\" : 1, \"d\" : 2 };
                m.b = undefined;
                return @keys(m);
            })()"
        )),
        ["d"]
    );
    assert_eq!(
        strings(&eval(
            &mut i,
            "@keys(@mergeMaps({ \"b\" : 1, \"d\" : 2 }, { \"a\" : 3, \"c\" : 4 }))"
        )),
        ["a", "b", "c", "d"]
    );
    assert_eq!(
        strings(&eval(
            &mut i,
            "@keys(mergeMaps({ \"b\" : 1, \"d\" : 2 }, { \"a\" : 3, \"c\" : 4 }))"
        )),
        ["a", "b", "c", "d"]
    );
    // And so a map prints in key order.
    assert_eq!(
        eval(&mut i, "toString({ \"b\" : 1, \"a\" : 2 })").as_str(),
        Some("{ a : 2 , b : 1 }")
    );
}

#[test]
fn version_members_compare_by_ordinal_through_the_std_overload() {
    let mut i = std_interp();
    // context.fs implements this overload on the sort order of enum keys.
    const V740: &str = "FeatureScriptVersionNumber.V740_PROPAGATE_PROPERTIES_IN_PATTERNS";
    const V186: &str = "FeatureScriptVersionNumber.V186_PLANE_COORDINATES";
    const V1000: &str = "FeatureScriptVersionNumber.V1000_FEATURESCRIPT_V1K";
    const V989: &str = "FeatureScriptVersionNumber.V989_ENCLOSE_DONT_DELETE_SKETCHES";
    let mut at_or_later = |expr: String| {
        eval_in(&mut i, "onshape/std/context.fs", &expr)
            .as_bool()
            .unwrap_or_else(|| panic!("not a boolean: {expr}"))
    };
    assert!(at_or_later(format!("isAtVersionOrLater({V740}, {V186})")));
    assert!(!at_or_later(format!("isAtVersionOrLater({V186}, {V740})")));
    assert!(at_or_later(format!("isAtVersionOrLater({V186}, {V186})")));
    assert!(at_or_later(format!("isAtVersionOrLater({V1000}, {V989})")));
    assert!(!at_or_later(format!("isAtVersionOrLater({V989}, {V1000})")));
}
