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

use fs_interp::{Error, Interp, MemoryLoader, StubKernel, Value};
use std::path::PathBuf;

const CUSTOM_TYPES: &str = r#"
    export type Money typecheck canBeMoney;
    export predicate canBeMoney(value) { value is map; value.cents is number; }
    export function makeMoney(cents) returns Money { return { "cents" : cents }; }
    export function badMoney() returns Money { return { "cents" : "not a number" }; }
    export function preserveMoney(value is Money) returns map { return value; }
    export enum Color { RED, GREEN }
    export function green() returns Color { return "GREEN"; }
    export function answer() returns number { return 42; }
    export function badAnswer() returns number { return "42"; }
    export const moneyFromLambda = function(cents) returns Money {
        return { "cents" : cents };
    };
"#;

fn interp(source: &str) -> Interp {
    let mut loader = MemoryLoader::default();
    loader
        .modules
        .insert("test/main.fs".to_string(), source.to_string());
    Interp::new(Box::new(StubKernel::new()), Box::new(loader))
}

fn eval(source: &str, expression: &str) -> Value {
    let mut interp = interp(source);
    let module = interp.load_module("test/main.fs").unwrap();
    interp.eval_in(&module, expression).unwrap()
}

fn eval_err(source: &str, expression: &str) -> String {
    let mut interp = interp(source);
    let module = interp.load_module("test/main.fs").unwrap();
    match interp.eval_in(&module, expression) {
        Ok(value) => panic!("expected an error, got {value}"),
        Err(error) => error.to_string(),
    }
}

fn std_interp() -> Option<Interp> {
    let dir = std::env::var("FS_STD_CORPUS")
        .map(PathBuf::from)
        .ok()
        .or_else(|| {
            let here = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
            [
                "../../../feature_script_std",
                "../../../onshape-std-library-mirror",
            ]
            .iter()
            .map(|candidate| here.join(candidate))
            .find(|candidate| candidate.is_dir())
        })?;
    Some(Interp::with_std_dir(dir))
}

#[test]
fn custom_return_type_tags_a_compatible_value() {
    assert_eq!(
        eval(CUSTOM_TYPES, "makeMoney(7) is Money").as_bool(),
        Some(true)
    );
    assert_eq!(
        eval(CUSTOM_TYPES, "makeMoney(7).cents").as_number(),
        Some(7.0)
    );
    assert_eq!(
        eval(CUSTOM_TYPES, "moneyFromLambda(8) is Money").as_bool(),
        Some(true)
    );
}

#[test]
fn custom_return_type_rejects_an_incompatible_value() {
    let error = eval_err(CUSTOM_TYPES, "badMoney()");
    assert!(error.contains("canBeMoney"), "{error}");
    assert!(error.contains("Money"), "{error}");
}

#[test]
fn enum_return_type_coerces_a_member_name() {
    assert_eq!(eval(CUSTOM_TYPES, "green() is Color").as_bool(), Some(true));
    assert_eq!(
        eval(CUSTOM_TYPES, "green() == Color.GREEN").as_bool(),
        Some(true)
    );
}

#[test]
fn builtin_return_type_validates_without_stripping_custom_tags() {
    assert_eq!(eval(CUSTOM_TYPES, "answer()").as_number(), Some(42.0));
    assert_eq!(
        eval(CUSTOM_TYPES, "preserveMoney(makeMoney(1)) is Money").as_bool(),
        Some(true)
    );
    assert_eq!(
        eval(CUSTOM_TYPES, "preserveMoney(makeMoney(1)) is map").as_bool(),
        Some(true)
    );
}

#[test]
fn builtin_return_type_rejects_an_incompatible_value() {
    let error = eval_err(CUSTOM_TYPES, "badAnswer()");
    assert!(error.contains("number"), "{error}");
}

#[test]
fn custom_is_checks_the_tag_while_as_runs_the_predicate() {
    assert_eq!(
        eval(CUSTOM_TYPES, "{ \"cents\" : 1 } is Money").as_bool(),
        Some(false)
    );
    assert_eq!(
        eval(CUSTOM_TYPES, "canBeMoney({ \"cents\" : 1 })").as_bool(),
        Some(true)
    );
    assert_eq!(
        eval(CUSTOM_TYPES, "({ \"cents\" : 1 } as Money) is Money").as_bool(),
        Some(true)
    );
    assert_eq!(
        eval(CUSTOM_TYPES, "(makeMoney(1) as map) is Money").as_bool(),
        Some(false)
    );
}

#[test]
fn std_functions_return_their_declared_custom_types() {
    let Some(mut interp) = std_interp() else {
        return;
    };
    let geometry = interp.load_module("onshape/std/geometry.fs").unwrap();
    let expressions = [
        "rotationAround(line(vector(0, 0, 0) * meter, vector(0, 0, 1)), 90 * degree) is Transform",
        "rotationAround(line(vector(0, 0, 0) * meter, vector(0, 0, 1)), 90 * degree).translation is Vector",
        "transform(rotationMatrix3d(vector(0, 0, 1), 90 * degree), vector(1, 2, 3) * meter) is Transform",
        "(vector(1, 2, 3) + vector(4, 5, 6)) is Vector",
        "plane(WORLD_ORIGIN, Z_DIRECTION) is Plane",
        "coordSystem(WORLD_ORIGIN, X_DIRECTION, Z_DIRECTION) is CoordSystem",
        "qEverything() is Query",
        "mapArray(vector(1, 2, 3), x => x) is Vector",
        "resize(vector(1, 2, 3), 2) is Vector",
    ];
    for expression in expressions {
        assert_eq!(
            interp.eval_in(&geometry, expression).unwrap().as_bool(),
            Some(true),
            "{expression}"
        );
    }
}

#[test]
fn std_is_contract_distinguishes_raw_values_from_tagged_values() {
    let Some(mut interp) = std_interp() else {
        return;
    };
    let geometry = interp.load_module("onshape/std/geometry.fs").unwrap();
    let expressions = [
        ("[1, 2, 3] is Vector", false),
        ("canBeVector([1, 2, 3])", true),
        ("vector([1, 2, 3]) is Vector", true),
        ("is3dDirection([0, 0, 1])", false),
        ("is3dDirection(vector(0, 0, 1))", true),
        ("is2dPoint([0 * meter, 0 * meter])", false),
        ("is2dPoint(vector(0, 0) * meter)", true),
        ("{ queryType : QueryType.EVERYTHING } is Query", false),
        ("canBeQuery({ queryType : QueryType.EVERYTHING })", true),
        (
            "({ queryType : QueryType.EVERYTHING } as Query) is Query",
            true,
        ),
        (
            "@newContext(FeatureScriptVersionNumberCurrent) is Context",
            false,
        ),
        (
            "canBeContext(@newContext(FeatureScriptVersionNumberCurrent))",
            true,
        ),
        ("newContext() is Context", true),
        ("1 is number", true),
        ("[] is array", true),
        ("{} is map", true),
    ];
    for (expression, expected) in expressions {
        assert_eq!(
            interp.eval_in(&geometry, expression).unwrap().as_bool(),
            Some(expected),
            "{expression}"
        );
    }
}

#[test]
fn error_size_stays_within_the_adr_013_limit() {
    assert!(std::mem::size_of::<Error>() <= 128);
}
