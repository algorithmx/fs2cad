//! A kernel builtin may call back into FeatureScript that reaches another
//! builtin: the kernel stays available for the nested call (retires R05, the
//! detached-kernel limitation).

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

use common::{std_dir, strings};
use fs_interp::{BuiltinResult, DirLoader, Host, Interp, Kernel, MemoryLoader, NativeValue, Value};
use std::any::Any;
use std::cell::RefCell;
use std::rc::Rc;

/// One builtin dispatch, entered (`entered`) or returned.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Mark {
    pub name: String,
    pub entered: bool,
}

/// The kernel's `Context`.
#[derive(Debug)]
struct Ctx;

impl NativeValue for Ctx {
    fn type_name(&self) -> &str {
        "Context"
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}

/// What the kernel answers for `@evaluateQuery`.
const ENTITIES: [&str; 2] = ["e1", "e2"];

/// A kernel whose builtins call FeatureScript functions through the host.
#[derive(Default)]
pub struct CallbackKernel {
    pub log: RefCell<Vec<Mark>>,
}

impl Kernel for CallbackKernel {
    fn builtin(&self, name: &str, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
        self.log.borrow_mut().push(Mark::new(name, true));
        // Call a FeatureScript function, surfacing any error with its kind.
        let call = |host: &mut dyn Host, function: &str, args: Vec<Value>| match host
            .call(function, args)
        {
            Ok(value) => BuiltinResult::Value(value),
            Err(e) => BuiltinResult::Fail(e),
        };
        let result = match name {
            // `@outer(x)`: hands `x` to the FeatureScript function `helper`,
            // which calls `@inner`.
            "@outer" => call(host, "helper", vec![args[0].clone()]),
            "@inner" => {
                BuiltinResult::Value(Value::Number(args[0].as_number().unwrap_or(0.0) + 1.0))
            }
            // `@loop(n)`: FeatureScript `again` calls `@loop` again, forever.
            "@loop" => call(host, "again", vec![args[0].clone()]),
            // `@probe(context, query)`: FeatureScript that itself reaches
            // `@isContext` (through `canBeContext`) and `@evaluateQuery`.
            "@probe" => call(host, "probe", vec![args[0].clone(), args[1].clone()]),
            // `@host`: what a builtin can ask of the interpreter.
            "@host" => {
                let vector = host
                    .call("vector", vec![1.0.into(), 2.0.into(), 3.0.into()])
                    .unwrap();
                let is_vector = host.is_type(&vector, "Vector").unwrap();
                let meter = host.global("meter").unwrap();
                let everything = host.enum_member("QueryType", "EVERYTHING").unwrap();
                let is_member = host.is_type(&everything, "QueryType").unwrap();
                // `as Context` runs the std typecheck, which calls `@isContext`
                // back on this kernel while `@host` is still in flight.
                let context = host.cast(Value::native(Ctx), "Context").unwrap();
                let is_context = host.is_type(&context, "Context").unwrap();
                BuiltinResult::Value(Value::array(vec![
                    vector,
                    is_vector.into(),
                    meter,
                    everything,
                    is_member.into(),
                    is_context.into(),
                ]))
            }
            "@newContext" => BuiltinResult::Value(Value::native(Ctx)),
            "@isContext" => BuiltinResult::Value(Value::Bool(
                args.first().is_some_and(|a| a.as_native::<Ctx>().is_some()),
            )),
            "@evaluateQuery" => BuiltinResult::Value(Value::array(
                ENTITIES.iter().map(|e| Value::from(*e)).collect(),
            )),
            _ => BuiltinResult::NotHandled,
        };
        self.log.borrow_mut().push(Mark::new(name, false));
        result
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl Mark {
    fn new(name: &str, entered: bool) -> Self {
        Mark {
            name: name.to_string(),
            entered,
        }
    }
}

const SRC: &str = "
FeatureScript 2960.0;
export function helper(x is number) { return @inner(x) * 10; }
export function again(n is number) { return @loop(n + 1); }
";

const STD_SRC: &str = "
FeatureScript 2960.0;
import(path : \"onshape/std/geometry.fs\", version : \"\");
import(path : \"onshape/std/context.fs\", version : \"\");
import(path : \"onshape/std/evaluate.fs\", version : \"\");
import(path : \"onshape/std/query.fs\", version : \"\");
export function probe(context is Context, query is Query) {
    return [canBeContext(context), evaluateQuery(context, query)];
}
";

/// An interpreter over the callback kernel whose `main` module is `src`.
fn load(src: &str, with_std: bool) -> (Interp, Rc<fs_interp::env::ModuleEnv>) {
    let mut loader = MemoryLoader::default();
    loader
        .modules
        .insert("test/main.fs".into(), src.to_string());
    if with_std {
        loader.fallback = Some(Box::new(DirLoader { root: std_dir() }));
    }
    let mut interp = Interp::new(Box::new(CallbackKernel::default()), Box::new(loader));
    let module = interp.load_module("test/main.fs").unwrap();
    (interp, module)
}

fn log(interp: &Interp) -> Vec<Mark> {
    interp
        .kernel
        .as_any()
        .downcast_ref::<CallbackKernel>()
        .unwrap()
        .log
        .borrow()
        .clone()
}

fn clear_log(interp: &Interp) {
    interp
        .kernel
        .as_any()
        .downcast_ref::<CallbackKernel>()
        .unwrap()
        .log
        .borrow_mut()
        .clear();
}

fn marks(pairs: &[(&str, bool)]) -> Vec<Mark> {
    pairs
        .iter()
        .map(|(name, entered)| Mark::new(name, *entered))
        .collect()
}

#[test]
fn a_builtin_can_call_featurescript_that_reaches_another_builtin() {
    let (mut i, m) = load(SRC, false);
    assert_eq!(i.eval_in(&m, "@outer(4)").unwrap().as_number(), Some(50.0));
    // `@inner` ran while `@outer` was still in flight.
    assert_eq!(
        log(&i),
        marks(&[
            ("@outer", true),
            ("@inner", true),
            ("@inner", false),
            ("@outer", false),
        ])
    );
}

#[test]
fn nested_builtins_run_on_the_real_std_library() {
    let (mut i, m) = load(STD_SRC, true);
    // `as Context` is what `newContext()` does: it runs the std typecheck
    // `canBeContext`, itself a builtin call (`is Context` only reads the tag).
    let v = i
        .eval_in(&m, "@probe(@newContext() as Context, qEverything())")
        .unwrap();
    let items = v.as_array().unwrap();
    assert_eq!(items[0].as_bool(), Some(true));
    assert_eq!(strings(&items[1]), ["e1", "e2"]);
    assert_eq!(
        log(&i),
        marks(&[
            ("@newContext", true),
            ("@newContext", false),
            ("@isContext", true),
            ("@isContext", false),
            ("@probe", true),
            ("@isContext", true),
            ("@isContext", false),
            ("@evaluateQuery", true),
            ("@evaluateQuery", false),
            ("@probe", false),
        ])
    );
}

#[test]
fn re_entrant_depth_is_bounded() {
    let (mut i, m) = load(SRC, false);
    let err = i.eval_in(&m, "@loop(0)").unwrap_err();
    assert!(
        err.to_string()
            .contains("kernel re-entrancy depth exceeded (64) at `@loop`"),
        "{err}"
    );
    // A smaller bound holds too, and counts the dispatches that did run.
    clear_log(&i);
    i.max_kernel_depth = 10;
    let err = i.eval_in(&m, "@loop(0)").unwrap_err();
    assert!(err.to_string().contains("(10) at `@loop`"), "{err}");
    assert_eq!(
        log(&i)
            .iter()
            .filter(|mark| mark.name == "@loop" && mark.entered)
            .count(),
        10
    );
    // The interpreter is intact afterwards.
    assert_eq!(i.eval_in(&m, "@inner(1)").unwrap().as_number(), Some(2.0));
}

#[test]
fn a_builtin_can_use_the_host() {
    let (mut i, m) = load(STD_SRC, true);
    let items = i
        .eval_in(&m, "@host()")
        .unwrap()
        .as_array()
        .unwrap()
        .clone();
    assert_eq!(strings(&items[0]), ["1", "2", "3"]);
    assert_eq!(items[1].as_bool(), Some(true));
    assert_eq!(
        items[2]
            .get(&Value::from("value"))
            .and_then(|v| v.as_number()),
        Some(1.0)
    );
    assert_eq!(items[3].to_fs_string(), "EVERYTHING");
    assert_eq!(items[4].as_bool(), Some(true));
    assert_eq!(items[5].as_bool(), Some(true));
    // The cast's typecheck reached the kernel inside `@host`.
    assert_eq!(
        log(&i)
            .iter()
            .filter(|mark| mark.name == "@isContext" && mark.entered)
            .count(),
        1
    );
}
