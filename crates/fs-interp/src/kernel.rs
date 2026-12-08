//! The kernel seam.
//!
//! Every geometry-facing operation in the FeatureScript standard library
//! bottoms out in an `@builtin` call: `opExtrude` is FeatureScript that
//! validates its arguments and then calls `@opExtrude(context, id, definition)`;
//! `evPlane` calls `@evPlane`; a `Context` is whatever `@newContext` returns.
//! So a geometry kernel plugs in by implementing [`Kernel::builtin`] for those
//! names. Pure-language builtins (`@size`, `@sqrt`, `@match`, ...) are handled
//! by the interpreter before the kernel is consulted (see `intrinsics.rs`).

use crate::error::{Error, EvalResult};
use crate::value::{EnumValue, NativeValue, Value};
use crate::version::{is_at_version_or_later, member_version, version_number};
use std::any::Any;
use std::cell::{Cell, RefCell};

/// The interpreter as seen from inside a kernel builtin: a way to call
/// FeatureScript functions (std constructors such as `plane`, `vector`,
/// `qTransient`), read globals (`meter`, `QueryType`) and apply type tags,
/// so a kernel can return values that satisfy the std library's typecheck
/// predicates without re-implementing them.
///
/// Names resolve in the module that made the builtin call, then in the
/// exports of every loaded module. A host call runs real FeatureScript, which
/// may itself reach an `@builtin`: that one is dispatched to the kernel
/// before the first call returns (see [`Kernel`]).
pub trait Host {
    fn call(&mut self, name: &str, args: Vec<Value>) -> EvalResult<Value>;
    fn global(&mut self, name: &str) -> EvalResult<Value>;
    /// `value as Type` (runs the typecheck predicate and tags).
    fn cast(&mut self, value: Value, type_name: &str) -> EvalResult<Value>;
    /// `value is Type`.
    fn is_type(&mut self, value: &Value, type_name: &str) -> EvalResult<bool>;
    /// The member `enum_name.member_name` (`EdgeConvexityType.CONVEX`), for a
    /// builtin whose result is an enum value. Resolves the enum where host
    /// names resolve.
    fn enum_member(&mut self, enum_name: &str, member: &str) -> EvalResult<Value> {
        let ty = self.global(enum_name)?;
        let Value::EnumType(def) = ty.untagged() else {
            return Err(Error::type_error(format!(
                "host: `{enum_name}` is not an enum"
            )));
        };
        let Some(index) = def.members.iter().position(|m| m == member) else {
            return Err(Error::name(format!(
                "enum `{enum_name}` has no member `{member}`"
            )));
        };
        Ok(Value::Enum(EnumValue {
            def: def.clone(),
            index,
        }))
    }
}

/// Outcome of asking a kernel to handle a builtin.
pub enum BuiltinResult {
    Value(Value),
    /// The kernel does not implement this builtin. The interpreter reports it
    /// as an `Unimplemented` error naming the builtin.
    NotHandled,
    /// The kernel raised a FeatureScript-visible error (becomes a `throw` of
    /// the given value, so `try` can catch it).
    Throw(Value),
    /// Fatal kernel failure with a message (a `Runtime` error).
    Error(String),
    /// Any other interpreter error the kernel wants to surface with its kind
    /// intact — in particular `Unimplemented`, which `try`/`catch` will not
    /// swallow, so a missing query type or evaluation inside a std feature
    /// fails the run instead of silently producing nothing.
    Fail(crate::error::Error),
}

/// The `@builtin` calls the interpreter does not handle itself.
///
/// `builtin` takes `&self`, and is re-entrant: a [`Host::call`] made from
/// inside it can run FeatureScript that reaches another `@builtin`, which is
/// dispatched to the same kernel before the first call returns (at most
/// `Interp::max_kernel_depth` deep). A kernel therefore keeps its mutable
/// state in cells, and must not hold a borrow of that state across a host
/// call, or the nested call finds it taken.
pub trait Kernel {
    /// Handle `@name(args...)`. `name` includes the leading `@`.
    fn builtin(&self, name: &str, args: &[Value], host: &mut dyn Host) -> BuiltinResult;

    /// Called for `@print` output. Defaults to stdout.
    fn print(&self, text: &str) {
        print!("{text}");
    }

    /// For downcasting the kernel back to the concrete type (e.g. to read a
    /// [`StubKernel`]'s recorded calls). Implement as `self`.
    fn as_any(&self) -> &dyn Any;
}

/// A `Context` handle produced by [`StubKernel`]: all the stub keeps is the
/// FeatureScript version it runs at.
#[derive(Debug)]
pub struct StubContext {
    version: Cell<f64>,
}

impl NativeValue for StubContext {
    fn type_name(&self) -> &str {
        "Context"
    }
    fn as_any(&self) -> &dyn Any {
        self
    }
}

impl StubContext {
    /// The version the context reports. While a feature started with an
    /// `asVersion` holdback is active, that is the holdback (`context.fs`).
    pub fn version(&self) -> f64 {
        self.version.get()
    }
}

/// A record of one builtin the stub was asked for but does not implement.
#[derive(Debug, Clone)]
pub struct RecordedCall {
    pub name: String,
    pub args: Vec<Value>,
}

/// A feature the stub has started and not yet ended.
#[derive(Debug, Clone)]
struct OpenFeature {
    context: usize,
    id: Vec<String>,
    /// Version to restore when the feature ends, if it holds the context back.
    restore: Option<f64>,
}

/// Per context, the feature ids `@startFeature` was called with, in order.
#[derive(Debug, Default)]
struct StartLog {
    contexts: Vec<(usize, Vec<Vec<String>>)>,
}

impl StartLog {
    fn record(&mut self, context: usize, id: Vec<String>) {
        let log = match self.contexts.iter_mut().find(|(c, _)| *c == context) {
            Some((_, log)) => log,
            None => {
                self.contexts.push((context, Vec::new()));
                &mut self.contexts.last_mut().unwrap().1
            }
        };
        log.push(id);
    }

    /// When `id` was first started on `context`: 0 for the first feature.
    fn position(&self, context: usize, id: &[String]) -> Option<usize> {
        self.contexts
            .iter()
            .find(|(c, _)| *c == context)
            .and_then(|(_, log)| log.iter().position(|started| started == id))
    }
}

/// A kernel with no geometry. It understands just enough for the pure parts
/// of the standard library to load — contexts and their versions, feature
/// bookkeeping — and records every other builtin it is asked for, returning
/// `NotHandled` so the interpreter raises `Unimplemented`.
///
/// Useful for tests and for discovering which builtins a feature needs.
#[derive(Default)]
pub struct StubKernel {
    pub calls: RefCell<Vec<RecordedCall>>,
    pub output: RefCell<String>,
    /// Version of a context created without one.
    pub version: f64,
    started: RefCell<StartLog>,
    /// Features started and not yet ended, outermost first.
    open: RefCell<Vec<OpenFeature>>,
}

/// Contexts are told apart by the address of their handle.
fn context_key(context: &StubContext) -> usize {
    context as *const StubContext as usize
}

impl StubKernel {
    pub fn new() -> Self {
        StubKernel {
            version: 2960.0,
            ..Default::default()
        }
    }

    /// The `FeatureScriptVersionNumber` member for `version`, so that it is a
    /// value of that enum as in Onshape; the number itself if the std enum is
    /// not loaded or has no such member.
    fn version_value(&self, host: &mut dyn Host, version: f64) -> Value {
        if let Ok(ty) = host.global("FeatureScriptVersionNumber") {
            if let Value::EnumType(def) = ty.untagged() {
                if let Some(index) = def
                    .members
                    .iter()
                    .position(|m| member_version(m) == Some(version))
                {
                    return Value::Enum(EnumValue {
                        def: def.clone(),
                        index,
                    });
                }
            }
        }
        Value::Number(version)
    }

    /// `@startFeature`, `@endFeature` and `@abortFeature`: record the order
    /// features start in (which `@valuesSortedById` sorts by), and apply an
    /// `asVersion` holdback to the context until the feature ends.
    fn feature(&self, name: &str, args: &[Value]) -> BuiltinResult {
        let Some(context) = args.first().and_then(|a| a.as_native::<StubContext>()) else {
            return BuiltinResult::Error(format!("{name} expects a Context"));
        };
        let Some(id) = args.get(1).and_then(id_components) else {
            return BuiltinResult::Error(format!("{name} expects an Id, an array of strings"));
        };
        if name == "@startFeature" {
            let holdback = args
                .get(2)
                .and_then(|d| d.get(&Value::from("asVersion")))
                .and_then(|v| version_number(&v));
            self.started
                .borrow_mut()
                .record(context_key(context), id.clone());
            let restore = holdback.map(|holdback| {
                let running = context.version();
                context.version.set(running.min(holdback));
                running
            });
            self.open.borrow_mut().push(OpenFeature {
                context: context_key(context),
                id,
                restore,
            });
            // The token the caller hands back to `@abortFeature`.
            return BuiltinResult::Value(Value::empty_map());
        }
        let mut open = self.open.borrow_mut();
        let mine = |f: &OpenFeature| f.context == context_key(context) && f.id == id;
        if let Some(feature) = open.iter().rposition(mine).map(|at| open.remove(at)) {
            if let Some(restore) = feature.restore {
                context.version.set(restore);
            }
        }
        BuiltinResult::Value(Value::Undefined)
    }
}

/// The components of an `Id` value.
fn id_components(value: &Value) -> Option<Vec<String>> {
    value
        .as_array()?
        .iter()
        .map(|part| part.as_str().map(str::to_string))
        .collect()
}

impl Kernel for StubKernel {
    fn builtin(&self, name: &str, args: &[Value], host: &mut dyn Host) -> BuiltinResult {
        let context = || args.first().and_then(|a| a.as_native::<StubContext>());
        match name {
            "@newContext" => {
                let version = args
                    .first()
                    .and_then(version_number)
                    .unwrap_or(self.version);
                BuiltinResult::Value(Value::native(StubContext {
                    version: Cell::new(version),
                }))
            }
            "@isContext" => BuiltinResult::Value(Value::Bool(context().is_some())),
            "@getCurrentVersion" => match context() {
                Some(context) => BuiltinResult::Value(self.version_value(host, context.version())),
                None => BuiltinResult::Error("@getCurrentVersion expects a Context".into()),
            },
            // `@isAtVersionOrLater(context, introduced [, asVersion])`: the version
            // the context runs at, lowered by the holdback, against `introduced`.
            "@isAtVersionOrLater" => match (context(), args.get(1)) {
                (Some(context), Some(introduced)) => {
                    match is_at_version_or_later(context.version(), introduced, args.get(2)) {
                        Some(at_or_later) => BuiltinResult::Value(Value::Bool(at_or_later)),
                        None => BuiltinResult::Error(format!(
                            "@isAtVersionOrLater expects a FeatureScriptVersionNumber, got {introduced}"
                        )),
                    }
                }
                _ => BuiltinResult::Error(
                    "@isAtVersionOrLater expects a Context and a FeatureScriptVersionNumber".into(),
                ),
            },
            // `@clampContextVersion(context, {"loadedContext" : other})` (derive.fs):
            // from here on `context` runs at no version newer than `other`.
            "@clampContextVersion" => {
                let clamp_to = args
                    .get(1)
                    .and_then(|definition| definition.get(&Value::from("loadedContext")))
                    .and_then(|loaded| loaded.as_native::<StubContext>().map(|c| c.version()));
                match (context(), clamp_to) {
                    (Some(context), Some(clamp_to)) => {
                        if clamp_to < context.version() {
                            context.version.set(clamp_to);
                        }
                        BuiltinResult::Value(Value::Undefined)
                    }
                    _ => BuiltinResult::Error(
                        "@clampContextVersion expects a Context and a map with a `loadedContext`"
                            .into(),
                    ),
                }
            }
            "@startFeature" | "@endFeature" | "@abortFeature" => self.feature(name, args),
            "@valuesSortedById" => match (context(), args.get(1).and_then(Value::as_map)) {
                (Some(context), Some(map)) => {
                    let (key, started) = (context_key(context), self.started.borrow());
                    let order = |id: &Value| {
                        started
                            .position(key, &id_components(id)?)
                            .map(|at| at as u64)
                    };
                    BuiltinResult::Value(crate::ids::values_sorted_by_id(map, order))
                }
                _ => BuiltinResult::Error("@valuesSortedById expects a Context and a map".into()),
            },
            _ => {
                self.calls.borrow_mut().push(RecordedCall {
                    name: name.to_string(),
                    args: args.to_vec(),
                });
                BuiltinResult::NotHandled
            }
        }
    }

    fn print(&self, text: &str) {
        self.output.borrow_mut().push_str(text);
    }

    fn as_any(&self) -> &dyn Any {
        self
    }
}
