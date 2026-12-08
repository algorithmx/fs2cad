//! Structured call stacks on errors: function, module, and line/column.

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

use common::{eval_err, std_dir, std_interp};
use fs_interp::{
    env::ModuleEnv, BuiltinResult, Error, Host, Interp, Kernel, MemoryLoader, SourcePos,
    StubKernel, Value, MAX_STACK_FRAMES,
};
use std::any::Any;
use std::rc::Rc;

const MAIN: &str = "FeatureScript 2960.0;
function outer() {
    return inner();
}
function inner() {
    return missingGlobal;
}
";

const LIB: &str = "FeatureScript 2960.0;
export function lib(x is number) {
    return explode(x);
}
function explode(x is number) {
    return x.nope;
}
";

const MAIN_WITH_LIB: &str = "FeatureScript 2960.0;
import(path : \"test/lib.fs\", version : \"0\");
export function go() {
    return lib(1);
}
";

fn load(modules: &[(&str, &str)]) -> (Interp, Rc<ModuleEnv>) {
    let mut loader = MemoryLoader::default();
    for (path, src) in modules {
        loader
            .modules
            .insert((*path).to_string(), (*src).to_string());
    }
    let mut i = Interp::new(Box::new(StubKernel::new()), Box::new(loader));
    let m = i.load_module("test/main.fs").unwrap();
    (i, m)
}

/// `(text, line, column)` of a position.
type Place = (String, u32, u32);

fn at(pos: &SourcePos) -> Place {
    (pos.module.clone(), pos.line, pos.column)
}

/// `(function, declaring module, call position)` of each frame, innermost first.
fn frames(err: &Error) -> Vec<(String, String, Option<Place>)> {
    err.call_stack
        .iter()
        .map(|f| {
            (
                f.function.clone(),
                f.module.clone(),
                f.call.as_deref().map(at),
            )
        })
        .collect()
}

#[test]
fn frames_name_the_function_its_module_and_the_call_site() {
    let (mut i, m) = load(&[("test/main.fs", MAIN)]);
    let err = i.eval_in(&m, "outer()").unwrap_err();
    // Line 6 is `    return missingGlobal;`.
    assert_eq!(
        at(err.position.as_ref().unwrap()),
        ("test/main.fs".into(), 6, 12)
    );
    assert_eq!(
        frames(&err),
        [
            (
                "inner".into(),
                "test/main.fs".into(),
                Some(("test/main.fs".into(), 3, 12))
            ),
            (
                "outer".into(),
                "test/main.fs".into(),
                Some(("<expr test/main.fs>".into(), 1, 1))
            ),
        ]
    );
    assert_eq!(
        err.to_string(),
        "name error: undefined identifier `missingGlobal` (test/main.fs:6:12)\n    \
         in inner@test/main.fs (called at test/main.fs:3:12)\n    \
         in outer@test/main.fs (called at <expr test/main.fs>:1:1)"
    );
}

#[test]
fn frames_cross_modules() {
    let (mut i, m) = load(&[("test/main.fs", MAIN_WITH_LIB), ("test/lib.fs", LIB)]);
    let err = i.eval_in(&m, "go()").unwrap_err();
    // lib.fs line 6 is `    return x.nope;`.
    assert_eq!(
        at(err.position.as_ref().unwrap()),
        ("test/lib.fs".into(), 6, 12)
    );
    assert_eq!(
        frames(&err),
        [
            (
                "explode".into(),
                "test/lib.fs".into(),
                Some(("test/lib.fs".into(), 3, 12))
            ),
            (
                "lib".into(),
                "test/lib.fs".into(),
                Some(("test/main.fs".into(), 4, 12))
            ),
            (
                "go".into(),
                "test/main.fs".into(),
                Some(("<expr test/main.fs>".into(), 1, 1))
            ),
        ]
    );
}

#[test]
fn an_error_binding_arguments_belongs_to_the_caller() {
    let src = "FeatureScript 2960.0;
function needs(x is number) { return x; }
function wrap() { return needs(\"s\"); }
";
    let (mut i, m) = load(&[("test/main.fs", src)]);
    // At top level there are no frames; the error sits in the evaluated text.
    let err = i.eval_in(&m, "needs(\"s\")").unwrap_err();
    assert!(err.call_stack.is_empty());
    assert_eq!(
        at(err.position.as_ref().unwrap()),
        ("<expr test/main.fs>".into(), 1, 1)
    );
    // Inside a function it is at the call site, in the caller's module.
    let err = i.eval_in(&m, "wrap()").unwrap_err();
    assert_eq!(
        at(err.position.as_ref().unwrap()),
        ("test/main.fs".into(), 3, 26)
    );
    assert_eq!(err.module.as_deref(), Some("test/main.fs"));
    assert_eq!(
        frames(&err),
        [(
            "wrap".into(),
            "test/main.fs".into(),
            Some(("<expr test/main.fs>".into(), 1, 1))
        )]
    );
}

/// A kernel that calls a FeatureScript function from inside a builtin.
struct Caller;

#[test]
fn a_lambda_written_in_the_evaluated_text_belongs_to_it() {
    let (mut i, m) = load(&[("test/main.fs", "function wrap(f) { return f(); }\n")]);
    // The lambda's body comes from the expression text, not from main.fs;
    // its call site is in main.fs.
    let err = i
        .eval_in(&m, "wrap(() => {\n    return missing;\n})")
        .unwrap_err();
    assert_eq!(
        at(err.position.as_ref().unwrap()),
        ("<expr test/main.fs>".into(), 2, 12)
    );
    assert_eq!(err.module.as_deref(), Some("test/main.fs"));
    assert_eq!(
        frames(&err),
        [
            (
                "<lambda>".into(),
                "test/main.fs".into(),
                Some(("test/main.fs".into(), 1, 27))
            ),
            (
                "wrap".into(),
                "test/main.fs".into(),
                Some(("<expr test/main.fs>".into(), 1, 1))
            )
        ]
    );
    assert_eq!(
        err.to_string(),
        "name error: undefined identifier `missing` (<expr test/main.fs>:2:12)\n    \
         in <lambda>@test/main.fs (called at test/main.fs:1:27)\n    \
         in wrap@test/main.fs (called at <expr test/main.fs>:1:1)"
    );
}

#[test]
fn a_function_expression_bound_to_a_name_is_reported_by_it() {
    // `geomOperations.fs` declares its operations this way.
    const SRC: &str = "FeatureScript 2960.0;
export const op = function(x is number) { return x.nope; };
export function go() {
    const helper = function() { return op(1); };
    return helper();
}
";
    let (mut i, m) = load(&[("test/main.fs", SRC)]);
    let err = i.eval_in(&m, "go()").unwrap_err();
    let names: Vec<&str> = err.call_stack.iter().map(|f| f.function.as_str()).collect();
    assert_eq!(names, ["op", "helper", "go"]);
    assert_eq!(
        err.call_stack
            .iter()
            .map(|f| f.call.as_deref().map(at))
            .collect::<Vec<_>>(),
        [
            Some(("test/main.fs".into(), 4, 40)),
            Some(("test/main.fs".into(), 5, 12)),
            Some(("<expr test/main.fs>".into(), 1, 1))
        ]
    );
    assert_eq!(
        at(err.position.as_ref().unwrap()),
        ("test/main.fs".into(), 2, 50)
    );
}

impl Kernel for Caller {
    fn builtin(&self, name: &str, _args: &[Value], host: &mut dyn Host) -> BuiltinResult {
        match name {
            "@call" => match host.call("inner", Vec::new()) {
                Ok(value) => BuiltinResult::Value(value),
                Err(e) => BuiltinResult::Fail(e),
            },
            _ => BuiltinResult::NotHandled,
        }
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

#[test]
fn a_call_from_the_kernel_has_no_call_site() {
    let mut loader = MemoryLoader::default();
    loader
        .modules
        .insert("test/main.fs".into(), MAIN.to_string());
    let mut i = Interp::new(Box::new(Caller), Box::new(loader));
    let m = i.load_module("test/main.fs").unwrap();
    let err = i.eval_in(&m, "@call()").unwrap_err();
    assert_eq!(
        at(err.position.as_ref().unwrap()),
        ("test/main.fs".into(), 6, 12)
    );
    assert_eq!(
        frames(&err),
        [("inner".into(), "test/main.fs".into(), None)]
    );
}

#[test]
fn the_stack_is_capped() {
    let src = "FeatureScript 2960.0;
function down(n is number) { return n <= 0 ? boom() : down(n - 1); }
";
    let (mut i, m) = load(&[("test/main.fs", src)]);
    let err = i.eval_in(&m, "down(100)").unwrap_err();
    assert!(
        err.to_string().contains("undefined identifier `boom`"),
        "{err}"
    );
    assert_eq!(err.call_stack.len(), MAX_STACK_FRAMES);
    assert!(err.call_stack.iter().all(|f| f.function == "down"));
}

#[test]
fn positions_in_the_std_library_are_real() {
    let mut i = std_interp();
    let err = eval_err(
        &mut i,
        "onshape/std/geometry.fs",
        "opPoint(newContext(), makeId(\"p\"), { \"point\" : vector(0, 0, 0) * meter })",
    );
    assert!(
        matches!(&err.kind, fs_interp::ErrorKind::Unimplemented(b) if b == "@opPoint"),
        "{err}"
    );
    let frame = &err.call_stack[0];
    assert_eq!(
        (frame.function.as_str(), frame.module.as_str()),
        ("opPoint", "onshape/std/geomOperations.fs")
    );
    // The error sits on the `@opPoint(...)` call in that file, and the call
    // came from the evaluated expression.
    let src = std::fs::read_to_string(std_dir().join("geomOperations.fs")).unwrap();
    let (line, column) = src
        .lines()
        .enumerate()
        .find_map(|(index, text)| {
            text.find("@opPoint(context, id, definition)").map(|at| {
                (
                    u32::try_from(index.saturating_add(1)).unwrap(),
                    u32::try_from(at.saturating_add(1)).unwrap(),
                )
            })
        })
        .unwrap();
    assert_eq!(
        at(err.position.as_ref().unwrap()),
        ("onshape/std/geomOperations.fs".into(), line, column)
    );
    assert_eq!(
        frame.call.as_deref().map(at),
        Some(("<expr onshape/std/geometry.fs>".into(), 1, 1))
    );
    assert!(
        err.to_string()
            .contains("in opPoint@onshape/std/geomOperations.fs"),
        "{err}"
    );
}
